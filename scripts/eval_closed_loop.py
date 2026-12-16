#!/usr/bin/env python3
"""폐루프 지향 성능 (NFR-03, EO-20) — 라이브 실행 CSV로 정지 RMS / 계단 응답 / 화면 끝 초기 획득 / LOS 보상 검증

사용 (실행 번호는 logs/<commit>_<번호>_camera.csv의 <번호>):
  python3 scripts/eval_closed_loop.py --commit c29bafc \
      --static 87 89 91 --step-los 93 95 97 --step-legacy 99 101 103 --edge 105 107

정의 (EO-20 12/13 결정)
  오차        : KCF bbox 중심 - 조준점 (TRACK 프레임만, 화면 좌표)
  정지 RMS    : 첫 TRACK 후 WARMUP_S초 이후, 2D 거리 RMS. 기준 ≤ 32px (화면 폭 5%)
  계단        : 조준점이 바뀐 프레임 = t0. 정착 = |오차| ≤ DEADZONE에 들어와 끝까지 머무는 첫 시각 - t0 (기준 ≤ 1.0s)
                오버슈트 = 조준점을 지나친 최대 px ÷ (조준점 - 계단 직전 2초 평균 위치) (기준 ≤ 20%)
                반응 지연 = 진행률 10% 도달 시각 - t0. 90% 도달 시간은 데드존 때문에 정의되지 않아 쓰지 않음
  화면 끝     : 첫 TRACK 프레임 = t0, 조준점(화면 중심)까지 정착·오버슈트 (NFR-03 항목 아님, 참고)
  LOS 보상    : world_x = bbox 중심 x + k·cap_pan 의 std. 서보가 돌아도 정지 표적이면 일정해야 함 → k 후보별 비교
  드롭 추정   : read_interval_ms / 33.3ms 반올림 - 1 을 누락 프레임으로 셈 (기준 30fps)
  시선각 (EO-29): CSV los_pan/los_tilt/los_rate_* (있을 때만). 정지 표적이면 서보가 돌아도 시선각은 일정하고
                시선각속도는 0 근처여야 함 → TRACK 프레임의 std·평균을 실행별로 출력
"""
import argparse, os
import numpy as np, pandas as pd

DEADZONE = 10.0      # 정착 판정 범위 ±px (제어 데드존과 같은 값)
WARMUP_S = 2.0       # 정지 RMS: 첫 TRACK 후 제외 구간
RMS_LIMIT, SETTLE_LIMIT, OVERSHOOT_LIMIT = 32.0, 1.0, 20.0


def load(path):
    d = pd.read_csv(path)
    d = d[(d.fsm_state == "TRACK") & (d.bbox_w > 0)].copy()
    d["t"] = d.t_ms / 1000.0
    d["cx"] = d.bbox_x + d.bbox_w / 2
    d["cy"] = d.bbox_y + d.bbox_h / 2
    d["ex"] = d.cx - d.sp_x
    d["ey"] = d.cy - d.sp_y
    return d


def settle_time(t, err, band, t0):
    """t0 이후 |err| ≤ band에 들어와 끝까지 머무는 첫 시각 - t0 (끝까지 못 머물면 NaN)"""
    out = np.abs(err) > band
    if not out.any():
        return 0.0
    last_out = np.where(out)[0].max()
    return np.nan if last_out + 1 >= len(t) else t[last_out + 1] - t0


def static_row(d):
    d = d[d.t >= d.t.iloc[0] + WARMUP_S]
    r = np.hypot(d.ex, d.ey)
    return {"frames": len(d), "rms_xy": np.sqrt((r ** 2).mean()),
            "rms_x": np.sqrt((d.ex ** 2).mean()), "rms_y": np.sqrt((d.ey ** 2).mean()),
            "mean_ex": d.ex.mean(), "mean_ey": d.ey.mean(), "max_r": r.max(),
            "pan_range": d.pan_cmd.max() - d.pan_cmd.min()}


def step_row(d):
    changed = d.sp_x != d.sp_x.iloc[0]
    if not changed.any():
        raise SystemExit("조준점 계단이 없는 실행입니다 (EO_SEEKER_STEP_PX 확인)")
    t0 = d.loc[changed, "t"].iloc[0]
    pre, post = d[(d.t >= t0 - 2.0) & (d.t < t0)], d[d.t >= t0]
    sp_new = post.sp_x.iloc[0]
    x0 = pre.cx.mean()
    t, cx = post.t.to_numpy(), post.cx.to_numpy()
    prog = (cx - x0) / (sp_new - x0)
    i10 = np.where(prog >= 0.10)[0]
    over = np.max(np.maximum(0.0, np.sign(sp_new - x0) * (cx - sp_new)))
    return {"mode": d.ctrl_mode.iloc[0], "pre_err": x0 - pre.sp_x.mean(),
            "delay_s": t[i10[0]] - t0 if len(i10) else np.nan,
            "settle_s": settle_time(t, cx - sp_new, DEADZONE, t0),
            "overshoot_px": over, "overshoot_pct": 100 * over / abs(sp_new - x0),
            "post_rms": np.sqrt(((cx[t - t0 >= 2.0] - sp_new) ** 2).mean()),
            "fps": 1000.0 / post.read_interval_ms.median()}


def edge_row(d):
    t, cx, sp = d.t.to_numpy(), d.cx.to_numpy(), d.sp_x.iloc[0]
    x0 = cx[0]
    over = np.max(np.maximum(0.0, np.sign(sp - x0) * (cx - sp)))
    return {"start_err": x0 - sp, "settle_s": settle_time(t, cx - sp, DEADZONE, t[0]),
            "overshoot_px": over, "overshoot_pct": 100 * over / abs(sp - x0)}


def drop_row(path):
    d = pd.read_csv(path).iloc[1:]           # 첫 행 간격은 ROI 선택 대기 시간이 섞임
    iv = d.read_interval_ms
    est = np.maximum(0, np.round(iv / (1000 / 30)) - 1)
    return {"frames": len(d), "fps": 1000 / iv.mean(), "iv_p95": iv.quantile(.95),
            "dropped_est": int(est.sum()), "drop_pct": 100 * est.sum() / (len(d) + est.sum())}


def world_row(d, ks):
    row = {"mode": d.ctrl_mode.iloc[0], "pan_range": d.pan_cmd.max() - d.pan_cmd.min(),
           "cx_range": d.cx.max() - d.cx.min()}
    for k in ks:
        row[f"std_k{k:g}"] = (d.cx + k * d.cap_pan).std()
    return row


def los_row(d):
    return {"mode": d.ctrl_mode.iloc[0], "pan_range": d.pan_cmd.max() - d.pan_cmd.min(),
            "tilt_range": d.tilt_cmd.max() - d.tilt_cmd.min(),
            "los_pan_std": d.los_pan.std(), "los_tilt_std": d.los_tilt.std(),
            "rate_pan_mean": d.los_rate_pan.mean(), "rate_pan_std": d.los_rate_pan.std(),
            "rate_tilt_mean": d.los_rate_tilt.mean(), "rate_tilt_std": d.los_rate_tilt.std()}


def table(title, rows):
    df = pd.DataFrame(rows)
    print(f"\n== {title} ==\n{df.round(2).to_string(index=False)}")
    num = df.select_dtypes("number").drop(columns="run")
    print("mean  " + "  ".join(f"{c}={v:.2f}" for c, v in num.mean().items()))
    if len(df) > 1:
        print("std   " + "  ".join(f"{c}={v:.2f}" for c, v in num.std().items()))
    return df


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--commit", required=True)
    ap.add_argument("--logs", default="logs")
    ap.add_argument("--static", type=int, nargs="*", default=[])
    ap.add_argument("--step-los", type=int, nargs="*", default=[])
    ap.add_argument("--step-legacy", type=int, nargs="*", default=[])
    ap.add_argument("--edge", type=int, nargs="*", default=[])
    ap.add_argument("--k", type=float, nargs="*", default=[14, 16, 18], help="LOS 보상 검증용 px/° 후보")
    a = ap.parse_args()
    path = lambda n: os.path.join(a.logs, f"{a.commit}_{n:03d}_camera.csv")
    pd.set_option("display.width", 200)
    verdict = {}

    # TRACK 프레임이 없는 실행(ROI 지정 전 종료 등)은 경고 후 건너뜀
    data = {}
    for n in dict.fromkeys(a.static + a.step_los + a.step_legacy + a.edge):
        d = load(path(n))
        if d.empty:
            print(f"[skip] run {n}: TRACK 프레임 없음 (ROI 지정 전 종료 등) - 집계에서 제외")
        else:
            data[n] = d
    ok = lambda runs: [n for n in runs if n in data]
    static, step_los, step_legacy, edge = ok(a.static), ok(a.step_los), ok(a.step_legacy), ok(a.edge)

    if static:
        df = table("정지 RMS", [{"run": n, **static_row(data[n])} for n in static])
        verdict["정지 RMS ≤ 32px"] = df.rms_xy.mean() <= RMS_LIMIT
        table("프레임 간격·드롭 추정 (정지 실행)", [{"run": n, **drop_row(path(n))} for n in static])
    for name, runs in (("계단 LOS", step_los), ("계단 legacy", step_legacy)):
        if runs:
            df = table(name, [{"run": n, **step_row(data[n])} for n in runs])
            verdict[f"{name} 정착 ≤ 1.0s (전 회차)"] = (df.settle_s <= SETTLE_LIMIT).all()
            verdict[f"{name} 오버슈트 ≤ 20% (전 회차)"] = (df.overshoot_pct <= OVERSHOOT_LIMIT).all()
    if edge:
        table("화면 끝 초기 획득 (참고)", [{"run": n, **edge_row(data[n])} for n in edge])
    moving = step_los + step_legacy + edge
    if moving:
        table("LOS 보상 검증: world_x = bbox 중심 x + k·cap_pan 의 std (작을수록 보상이 맞음)",
              [{"run": n, **world_row(data[n], a.k)} for n in moving])
        los_runs = [n for n in moving if "los_pan" in data[n].columns]
        if los_runs:
            table("시선각 일정성 (EO-29): 정지 표적이면 std·속도 모두 0 근처 (°, °/s)",
                  [{"run": n, **los_row(data[n])} for n in los_runs])

    if verdict:
        print("\n== NFR-03 판정 ==")
        for k, v in verdict.items():
            print(f"  {'PASS' if v else 'FAIL'}  {k}")


if __name__ == "__main__":
    main()
