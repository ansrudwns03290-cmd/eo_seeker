#!/usr/bin/env python3
"""재획득 후보의 원시 NCC 분포 (재획득 기준값 B 결정용)

REACQUIRE 검증을 실행한 프레임(raw_ncc >= 0)의 후보 박스를 GT와 비교해 진짜/가짜로 나누고,
두 그룹의 원시 NCC 분포와 기준값별 통과 수를 출력한다.

사용: python3 scripts/reacq_ncc_dist.py --commit <hash> [--clip occlusion_block_01]
      (logs/<commit>_<run>_<clip>.csv 와 data/aircraft/<clip>.gt_keys.csv 사용)

라벨 기준 (eval_accuracy와 같은 CLE 20px 기준)
  진짜: GT 보임(visible=1) + 후보 중심과 GT 중심 거리 ≤ 20px
  가짜: GT 안 보임(visible=0, 손·배경 후보) 또는 GT 보임인데 거리 > 20px
  제외: 전환 구간(visible=-1), GT 키프레임 범위 밖
"""
import argparse, glob, os, sys
import numpy as np, pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from eval_accuracy import interpolate_gt, CLE_TH  # noqa: E402

CAND_COLS = ["raw_ncc", "cand_x", "cand_y", "cand_w", "cand_h"]


def label_candidates(keys, pred):
    """CSV 1개 → 후보별 (frame, raw_ncc, conf, cle, visible, label)"""
    c = pred[pred["raw_ncc"] >= 0][["frame", "conf"] + CAND_COLS].copy()
    if c.empty:
        return c
    gt = interpolate_gt(keys, c["frame"].to_numpy(), "linear")
    c = c.merge(gt, on="frame", how="left")             # 키프레임 범위 밖은 GT가 NaN
    gcx, gcy = c["x"] + c["w"] / 2, c["y"] + c["h"] / 2
    ccx, ccy = c["cand_x"] + c["cand_w"] / 2, c["cand_y"] + c["cand_h"] / 2
    c["cle"] = np.hypot(gcx - ccx, gcy - ccy)
    vis = c["visible"]
    c["label"] = np.select(
        [vis == 1, vis == 0],
        [np.where(c["cle"] <= CLE_TH, "real", "fake"), "fake"],
        default="excluded")
    return c[["frame", "raw_ncc", "conf", "cle", "visible", "label"]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--commit", required=True)
    ap.add_argument("--clip", help="특정 클립만 (기본: GT가 있는 클립 전부)")
    ap.add_argument("--gt-dir", default="data/aircraft"); ap.add_argument("--logs", default="logs")
    ap.add_argument("--out", default="results")
    a = ap.parse_args()

    rows = []
    for gt_path in sorted(glob.glob(os.path.join(a.gt_dir, "*.gt_keys.csv"))):
        clip = os.path.basename(gt_path)[: -len(".gt_keys.csv")]
        if a.clip and clip != a.clip:
            continue
        keys = pd.read_csv(gt_path)
        for f in sorted(glob.glob(os.path.join(a.logs, f"{a.commit}_*_{clip}.csv"))):
            try:
                pred = pd.read_csv(f)
            except pd.errors.EmptyDataError:
                continue
            if "raw_ncc" not in pred.columns:
                raise SystemExit(f"raw_ncc 컬럼 없음 (기록 추가 전 커밋?): {f}")
            c = label_candidates(keys, pred)
            if c.empty:
                continue
            c.insert(0, "run", int(os.path.basename(f).split("_")[1]))
            c.insert(0, "clip", clip)
            rows.append(c)
    if not rows:
        raise SystemExit(f"REACQUIRE 후보 없음: {a.logs}/{a.commit}_*_<clip>.csv")

    df = pd.concat(rows, ignore_index=True)
    os.makedirs(a.out, exist_ok=True)
    out_path = os.path.join(a.out, f"reacq_ncc_{a.commit}.csv")
    df.to_csv(out_path, index=False)

    print("== 라벨별 원시 NCC 분포 ==")
    q = df.groupby("label")["raw_ncc"].describe(percentiles=[0.1, 0.5, 0.9])
    print(q.round(3).to_string())

    print("\n== 기준값별 통과 수 (raw_ncc >= 기준) ==")
    real, fake = df[df["label"] == "real"]["raw_ncc"], df[df["label"] == "fake"]["raw_ncc"]
    print(f"{'기준':>6} {'진짜 통과':>10} {'가짜 통과':>10}")
    for th in np.round(np.arange(0.30, 0.81, 0.05), 2):  # 부동소수 오차로 경계값이 어긋나지 않게
        print(f"{th:6.2f} {int((real >= th).sum()):5d}/{len(real):<4d} {int((fake >= th).sum()):5d}/{len(fake):<4d}")
    print(f"\n(현재 판정 0.60 ≈ 원시 0.39 / 후보별 상세: {out_path})")


if __name__ == "__main__":
    main()
