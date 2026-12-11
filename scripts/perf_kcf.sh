#!/usr/bin/env bash
# EO-39 후보 0: KCF 내부 핫스팟 프로파일링 (perf, 함수별 self 시간)
# 사용법: ./scripts/perf_kcf.sh [영상 이름...]   (기본: move_h_slow_01 occlusion_block_01)
set -euo pipefail
cd "$(dirname "$0")/.."

VIDEOS=("${@:-move_h_slow_01 occlusion_block_01}")
[[ $# -eq 0 ]] && VIDEOS=(move_h_slow_01 occlusion_block_01)
BIN="build/pi-release/eo_seeker"
HASH=$(git rev-parse --short HEAD)
OUT="results/eo39/perf_${HASH}"
mkdir -p "$OUT"

# perf 실행 파일 확인 (Pi 커널용 perf가 없으면 버전 붙은 perf_X.Y를 사용)
PERF=$(command -v perf || true)
if [[ -z "$PERF" ]] || ! "$PERF" --version > /dev/null 2>&1; then
  PERF=$(ls /usr/bin/perf_* 2>/dev/null | sort -V | tail -1 || true)
fi
[[ -n "$PERF" ]] || { echo "[FAIL] perf 없음: sudo apt install -y linux-perf"; exit 1; }
echo "[perf] $PERF ($("$PERF" --version))"

# 권한 + 환경 고정 (run_bench와 동일한 governor)
sudo sysctl -q -w kernel.perf_event_paranoid=-1 kernel.kptr_restrict=0
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor > /dev/null
cmake --build --preset pi-release -j4 > /dev/null
export EO_SEEKER_NO_DISPLAY=1

for name in "${VIDEOS[@]}"; do
  v="data/aircraft/${name}.mp4"
  [[ -f "$v" && -f "${v%.*}.roi" ]] || { echo "[SKIP] $name: 영상 또는 .roi 없음"; continue; }
  echo "[perf] $name 기록 중..."
       "$PERF" record -F 999 -o "$OUT/${name}.data" -- "$BIN" "$v" > "$OUT/${name}.run.log" 2>&1 \
       || echo "[WARN] $name 종료 코드 $? (로그: $OUT/${name}.run.log)"
    
  # 라이브러리(DSO)별 비중: KCF = libopencv_tracking/core, SEARCH 재탐색 = features2d/imgproc 쪽
  "$PERF" report -i "$OUT/${name}.data" --no-children --sort dso --stdio 2>/dev/null \
    | grep -v '^#' | sed '/^\s*$/d' | head -15 > "$OUT/${name}.dso.txt" || true
  # 함수별 self 시간 상위 40
  "$PERF" report -i "$OUT/${name}.data" --no-children --sort dso,sym --stdio 2>/dev/null \
    | grep -v '^#' | sed '/^\s*$/d' | head -40 > "$OUT/${name}.sym.txt" || true
  echo "== $name: DSO ==";  cat "$OUT/${name}.dso.txt"
  echo "== $name: 함수 상위 ==";  head -25 "$OUT/${name}.sym.txt"
done
echo "[Done] $OUT  (CSV는 logs/에 ${HASH}_*로 함께 생성됨)"
