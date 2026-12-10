#!/usr/bin/env python3
"""EO-39: TRACK 프레임 처리시간 구간 분해 (p95 꼬리 프레임 기준).

파일명 규칙: <commit>_<run>_<video>.csv  (aggregate_metrics.py와 동일)
사용 예: python3 scripts/breakdown_track.py results/bench_48f391e_20261118_222509 --out results/eo39
"""
import argparse, glob, os
import pandas as pd

# total_ms = read ~ visualize 전체 (main.cpp CSV 기록부 기준)
STAGES = ["read_ms", "preprocess_ms", "track_ms", "control_ms", "servo_ms", "visualize_ms"]
TRACK_SUB = ["track_kcf_ms", "track_resize_ms", "track_verify_ms", "track_periodic_ms"]


def parse_name(path):
    parts = os.path.basename(path)[:-4].split("_", 2)
    if len(parts) != 3 or not parts[1].isdigit():
        return None
    return parts[0], int(parts[1]), parts[2]


def frame_type(df):
    # periodic(30프레임) 블록이 돈 프레임 > verify(5프레임) 프레임 > 일반 프레임
    t = pd.Series("plain", index=df.index)
    t[df["track_verify_ms"] > 0] = "verify"
    t[df["track_periodic_ms"] > 0] = "periodic"
    return t


def per_run(df, meta):
    commit, run, video = meta
    t = df[df["fsm_state"] == "TRACK"].copy()
    if t.empty:
        return [], []
    t["track_other_ms"] = t["track_ms"] - t[TRACK_SUB].sum(axis=1)   # ROI clone·cvtColor 등
    t["unaccounted_ms"] = t["total_ms"] - t[STAGES].sum(axis=1)      # 구간 사이 오버헤드
    t["ftype"] = frame_type(t)

    p95 = t["total_ms"].quantile(0.95)
    tail = t[t["total_ms"] >= p95]          # 느린 쪽 상위 5% 프레임
    comps = ["read_ms", "preprocess_ms"] + TRACK_SUB + ["track_other_ms",
             "control_ms", "servo_ms", "visualize_ms", "unaccounted_ms"]

    base = {"commit": commit, "video": video, "run": run,
            "n_track": len(t), "n_tail": len(tail), "total_p95": p95,
            "patch_w_med": t["kcf_patch_w"].median(), "patch_h_med": t["kcf_patch_h"].median(),
            "upscaled_ratio": t["track_is_upscaled"].mean()}
    comp_rows = []
    for c in comps:
        comp_rows.append({**base, "comp": c,
                          "all_mean": t[c].mean(), "tail_mean": t[c].mean() if tail.empty else tail[c].mean(),
                          "all_p95": t[c].quantile(0.95)})
    type_rows = []
    for ft, g in t.groupby("ftype"):
        type_rows.append({**base, "ftype": ft, "share_all": len(g) / len(t),
                          "share_tail": (tail["ftype"] == ft).mean() if len(tail) else float("nan"),
                          "total_p50": g["total_ms"].median(), "total_p95_type": g["total_ms"].quantile(0.95)})
    return comp_rows, type_rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+", help="CSV가 있는 폴더들")
    ap.add_argument("--out", default="results/eo39")
    a = ap.parse_args()

    comp_rows, type_rows, skipped = [], [], []
    for f in sorted({f for d in a.dirs for f in glob.glob(os.path.join(d, "*.csv"))}):
        meta = parse_name(f)
        if meta is None:
            skipped.append((f, "파일명 규칙 불일치")); continue
        try:
            df = pd.read_csv(f)
        except pd.errors.EmptyDataError:
            skipped.append((f, "빈 파일")); continue
        c, t = per_run(df, meta)
        if not c:
            skipped.append((f, "TRACK 프레임 없음")); continue
        comp_rows += c; type_rows += t

    os.makedirs(a.out, exist_ok=True)
    if not comp_rows:
        print("[ERROR] 집계할 TRACK CSV가 없습니다. 경로를 확인하세요 (run_bench 결과는 <폴더>/csv).")
        for f, why in skipped:
            print(f"  {f}: {why}")
        raise SystemExit(1) 
    comp = pd.DataFrame(comp_rows); typ = pd.DataFrame(type_rows)
    comp.to_csv(os.path.join(a.out, "breakdown_runs.csv"), index=False)
    typ.to_csv(os.path.join(a.out, "frametype_runs.csv"), index=False)

    # 반복(run) 평균 — aggregate_metrics.py와 같은 집계 방식
    comp_s = (comp.groupby(["commit", "video", "comp"], sort=False)
              [["total_p95", "all_mean", "tail_mean", "all_p95"]].mean().reset_index())
    typ_s = (typ.groupby(["commit", "video", "ftype"])
             [["share_all", "share_tail", "total_p50", "total_p95_type"]].mean().reset_index())
    ctx = (comp.drop_duplicates(["commit", "video", "run"])
           .groupby(["commit", "video"])[["n_track", "patch_w_med", "patch_h_med", "upscaled_ratio"]]
           .mean().reset_index())
    comp_s.to_csv(os.path.join(a.out, "breakdown_summary.csv"), index=False)
    typ_s.to_csv(os.path.join(a.out, "frametype_summary.csv"), index=False)

    with pd.option_context("display.width", 200, "display.max_rows", 500):
        print("[영상별 맥락: TRACK 프레임 수, KCF 패치 크기 중앙값, 업스케일 비율]")
        print(ctx.round(2).to_string(index=False))
        print("\n[구간 분해: 전체 TRACK 평균 vs p95 꼬리 프레임 평균 (ms, run 평균)]")
        print(comp_s.round(2).to_string(index=False))
        print("\n[프레임 종류별: 전체 비중 / 꼬리 비중 / total p50·p95]")
        print(typ_s.round(3).to_string(index=False))
    if skipped:
        print("\n[제외된 파일]")
        for f, why in skipped:
            print(f"  {f}: {why}")


if __name__ == "__main__":
    main()
