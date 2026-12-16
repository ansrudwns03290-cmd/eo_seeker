#include <iostream>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <iomanip>
#include <string>
#include <fstream>
#include <streambuf>
#include <filesystem>
#include <memory>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <algorithm>
#include <csignal>
#include <deque>
#include <limits>

#include "input/VideoInput.hpp"
#include "common/Frame.hpp"
#include "common/FrameDropStats.hpp"
#include "preprocessing/Preprocessor.hpp"
#include "acquisition/AcquisitionManager.hpp"
#include "target_tracking/Tracker.hpp"
#include "state_estimation/StateEstimator.hpp"
#include "fsm/FsmModule.hpp"
#include "control/ControlCommand.hpp"
#include "control/LosGeometry.hpp"
#include "hardware_output/ServoOutput.hpp"
#include "common/DebugConfig.hpp"

// ============================================================
// [로그 자동 저장] 콘솔에 찍히는 모든 출력을 화면에도 보여주는 동시에
// "<커밋해시>_<순번>_<영상이름>.log" 파일로도 자동 저장한다.
// 코드가 바뀔 때마다 로그 파일명에 그 시점의 git 커밋 해시가 남아서,
// 나중에 "이 로그가 어떤 코드로 만들어졌는지" 헷갈릴 일이 없다.
// ============================================================

// 현재 작업 트리의 git 커밋 해시(짧은 형태)를 조회. git이 없거나 실패하면 "nogit" 반환.
static std::string getGitCommitHash() {
    std::array<char, 64> buffer{};
    std::string result;

    FILE* pipe;
    #ifdef _WIN32
        pipe = _popen("git rev-parse --short HEAD 2>NUL", "r");
    #else
        pipe = popen("git rev-parse --short HEAD 2>/dev/null", "r");
    #endif
        if (!pipe) return "nogit";

        while (fgets(buffer.data(), static_cast<int>(buffer.size()), pipe) != nullptr) {
            result += buffer.data();
        }

    #ifdef _WIN32
        _pclose(pipe);
    #else
        pclose(pipe);
#endif

    while (!result.empty() && (result.back() == '\n' || result.back() == '\r')) {
        result.pop_back();
    }
    return result.empty() ? "nogit" : result;
}

// std::cout/std::cerr에 찍히는 내용을 콘솔과 파일 두 곳에 동시에 기록하는 스트림버퍼
class TeeBuf : public std::streambuf {
public:
    TeeBuf(std::streambuf* b1, std::streambuf* b2) : m_buf1(b1), m_buf2(b2) {}

protected:
    // 문자열/버퍼 단위로 한 번에 넘어오는 쓰기는 문자 단위로 쪼개지 않고
    // 통째로 양쪽에 전달한다 (성능 핵심: operator<<의 대부분은 이 경로를 탄다).
    std::streamsize xsputn(const char* s, std::streamsize n) override {
        std::streamsize r1 = m_buf1->sputn(s, n);
        std::streamsize r2 = m_buf2->sputn(s, n);
        return std::min(r1, r2);
    }

    // xsputn이 처리하지 못하고 넘어온 한 글자짜리 예외 케이스에 대한 폴백
    int overflow(int c) override {
        if (c == EOF) return !EOF;
        int r1 = m_buf1->sputc(static_cast<char>(c));
        int r2 = m_buf2->sputc(static_cast<char>(c));
        return (r1 == EOF || r2 == EOF) ? EOF : c;
    }

    int sync() override {
        int r1 = m_buf1->pubsync();
        int r2 = m_buf2->pubsync();
        return (r1 == 0 && r2 == 0) ? 0 : -1;
    }

private:
    std::streambuf* m_buf1;
    std::streambuf* m_buf2;
};

// RAII 로거: 생성되는 순간부터 소멸될 때까지의 모든 std::cout/std::cerr 출력을
// 자동으로 로그 파일에도 남긴다. main()의 다른 모든 지역 변수보다 먼저 생성해야
// (즉 맨 첫 줄에 선언해야) 프로그램 실행 전체를 빠짐없이 기록할 수 있다.
class FileLogger {
public:
    FileLogger(int argc, char** argv) {
        namespace fs = std::filesystem;

        std::string gitHash    = getGitCommitHash();
        std::string videoLabel = (argc > 1) ? fs::path(argv[1]).stem().string() : "camera";

        // 실행 파일 위치로부터 프로젝트 루트를 탐색해 절대 경로로 logs/ 설정
        // → CWD와 무관하게 항상 <프로젝트루트>/logs/ 에 저장됨
        // build/eo_seeker, build/pi-debug/eo_seeker 등 빌드 깊이에 무관하게 동작
        fs::path exePath     = fs::weakly_canonical(fs::path(argv[0]));
        fs::path projectRoot = exePath.parent_path();
        while (projectRoot.has_parent_path() && !fs::exists(projectRoot / "src")) {
            projectRoot = projectRoot.parent_path();
        }
        fs::path logsDir = projectRoot / "logs";
        std::error_code ec;
        fs::create_directories(logsDir, ec);

        // 같은 커밋 해시로 이미 저장된 로그 개수를 세어 순번을 자동으로 매긴다.
        std::string prefix = gitHash + "_";
        int nextNum = 1;
        if (!ec && fs::exists(logsDir)) {
            for (const auto& entry : fs::directory_iterator(logsDir)) {
                if (entry.is_regular_file() && entry.path().filename().string().rfind(prefix, 0) == 0) {
                    nextNum++;
                }
            }
        }

        char numBuf[8];
        std::snprintf(numBuf, sizeof(numBuf), "%03d", nextNum);

        m_logPath = (logsDir / (gitHash + "_" + numBuf + "_" + videoLabel + ".log")).string();
        m_file.open(m_logPath);

        if (m_file.is_open()) {
            m_coutTee = std::make_unique<TeeBuf>(std::cout.rdbuf(), m_file.rdbuf());
            m_cerrTee = std::make_unique<TeeBuf>(std::cerr.rdbuf(), m_file.rdbuf());
            m_oldCoutBuf = std::cout.rdbuf(m_coutTee.get());
            m_oldCerrBuf = std::cerr.rdbuf(m_cerrTee.get());
            std::cout << "[Logger] 로그 저장 경로: " << m_logPath << std::endl;
        } else {
            std::cerr << "[Logger] 로그 파일을 열 수 없습니다: " << m_logPath << std::endl;
        }
    }

    // [Metrics] FileLogger가 만든 로그 파일 경로를 그대로 재사용해서, 프레임별 타이밍
    // CSV 파일명이 항상 같은 커밋 해시/순번/영상이름 규칙을 따르도록 한다.
    const std::string& logPath() const { return m_logPath; }

    ~FileLogger() {
        // std::cout/std::cerr을 원래 버퍼로 되돌려놓아야, 이 객체(및 파일 스트림)가
        // 먼저 소멸된 뒤에도 다른 static 객체가 cout을 안전하게 쓸 수 있다.
        if (m_oldCoutBuf) std::cout.rdbuf(m_oldCoutBuf);
        if (m_oldCerrBuf) std::cerr.rdbuf(m_oldCerrBuf);
    }

private:
    std::ofstream            m_file;
    std::unique_ptr<TeeBuf>  m_coutTee;
    std::unique_ptr<TeeBuf>  m_cerrTee;
    std::streambuf*          m_oldCoutBuf = nullptr;
    std::streambuf*          m_oldCerrBuf = nullptr;
    std::string              m_logPath;
};

// 실행 인자 규격 (재현 가능한 회귀 테스트용):
//   인자 없음                          -> 라이브 카메라(0번) 사용, ROI는 마우스로 직접 선택
//   <영상경로>                         -> 해당 영상 파일 재생.
//                                        같은 폴더에 동일한 이름의 .roi 프리셋 파일이 있으면
//                                        (예: data/test1.mp4 -> data/test1.roi, 내용은 "x y w h")
//                                        그 좌표를 자동으로 고정 ROI로 사용하고, 없으면 기존처럼
//                                        마우스로 직접 선택한 뒤 그 좌표를 .roi 파일로 자동 저장해서
//                                        다음 실행부터는 동일 파일에 대해 마우스 선택 없이 재사용됨
//   <영상경로> <x> <y> <w> <h>         -> 영상 파일 재생 + ROI 좌표 고정 (커맨드라인 인자가 .roi 프리셋 파일보다 항상 우선, .roi 파일에 저장되지는 않음)

// data/testN.mp4 같은 영상 파일과 같은 폴더에, 같은 이름에 확장자만 .roi인 파일이 있으면
// "x y w h" 형식의 좌표를 읽어 고정 ROI로 사용한다. 우선순위는 커맨드라인 좌표 인자보다는
// 낮고 마우스 수동 선택보다는 높다. 파일이 없거나 형식이 잘못되면 false를 반환해서
// 기존 동작(마우스 선택)으로 자연스럽게 넘어가게 한다.
static bool tryLoadRoiPreset(const std::string& videoPath, cv::Rect& outBox) {
    std::filesystem::path presetPath = std::filesystem::path(videoPath).replace_extension(".roi");

    std::ifstream in(presetPath);
    if (!in.is_open()) {
        return false; // 프리셋 파일이 없으면 조용히 폴백 (에러 아님)
    }

    int x, y, w, h;
    if (!(in >> x >> y >> w >> h)) {
        std::cerr << "[Warning] ROI 프리셋 파일 형식이 올바르지 않습니다: " << presetPath.string()
                  << " (\"x y w h\" 정수 4개 필요). 마우스 선택으로 대체합니다." << std::endl;
        return false;
    }

    outBox = cv::Rect(x, y, w, h);
    std::cout << "[Init] ROI 프리셋 파일 로드: " << presetPath.string()
              << " -> " << outBox << std::endl;
    return true;
}

// 마우스로 ROI를 처음 선택했을 때, 다음 실행부터는 동일 파일에 대해 자동으로 재사용할 수
// 있도록 같은 이름의 .roi 파일로 저장한다. 이 함수는 프리셋 파일이 "없어서" selectROI로
// 넘어온 경우에만 호출되므로, 기존 프리셋 파일을 실수로 덮어쓸 위험은 없다.
static void saveRoiPreset(const std::string& videoPath, const cv::Rect& box) {
    std::filesystem::path presetPath = std::filesystem::path(videoPath).replace_extension(".roi");
    std::ofstream out(presetPath);
    if (!out.is_open()) {
        std::cerr << "[Warning] ROI 프리셋 파일을 저장하지 못했습니다: " << presetPath.string() << std::endl;
        return;
    }
    out << box.x << " " << box.y << " " << box.width << " " << box.height << std::endl;
    std::cout << "[Init] ROI 프리셋 파일 저장 (다음 실행부터 자동 재사용됨): " << presetPath.string()
              << " -> " << box << std::endl;
}

// ============================================================
// [안전 종료] (코드 리뷰 5번) 헤드리스 라이브 시험은 ESC를 쓸 수 없어 Ctrl+C(SIGINT)로 끄게 된다.
// 기본 SIGINT 동작은 소멸자를 거치지 않고 즉시 종료하므로 ① ServoOutput 소멸자의 중립 복귀·PWM OFF가
// 실행되지 않고 ② metrics CSV의 마지막 버퍼가 유실된다.
// 핸들러에서는 플래그만 세우고(시그널 핸들러 안에서 안전한 작업만 수행), 메인 루프가 이를 보고
// 빠져나와 main()이 정상 반환 → 지역 객체 소멸자(서보 중립 복귀, CSV flush)가 실행되게 한다.
// 두 번째 신호는 기본 동작으로 되돌려 둬서, 루프가 멈춘 경우에도 Ctrl+C를 한 번 더 누르면 강제 종료된다.
// ============================================================
static volatile std::sig_atomic_t g_stop_signal = 0;

static void onStopSignal(int sig) {
    g_stop_signal = sig;
    std::signal(sig, SIG_DFL);
}

int main(int argc, char** argv) {
    // [검증용 스위치] 칼만 필터의 관성(예측 의존)이 "표적을 못 따라가는" 문제의 원인인지
    // 확인하기 위한 임시 진단용 플래그.
    // true  -> 칼만 보정값 대신 KCF 원시 측정 좌표를 그대로 서보/로그(estimated_pos)에 사용
    // false -> 원래 동작(칼만 보정값 사용)으로 복귀
    // 검증이 끝나면 false로 되돌리거나 이 스위치와 관련 분기를 제거할 것.
    const bool DEBUG_USE_RAW_KCF_POS = false;

    // [헤드리스 모드] 환경변수 EO_SEEKER_NO_DISPLAY=1이면 루프 안의 실시간 GUI 갱신
    // (cv::imshow / cv::waitKey)을 건너뛰고 콘솔 로그(및 DebugConfig::kEnableImageDump로
    // 저장되는 오버레이 이미지)로만 진행 상황을 확인한다. 초기 ROI 선택(cv::selectROI)은
    // 이 스위치와 무관하게 그대로 동작한다 — 원격 화면(X11 forwarding 등)으로 딱 한 번만
    // ROI를 고르고, 이후 루프는 화면 없이 로그만으로 지켜보는 용도.
    bool showGui = true;
    if (const char* noDisplayEnv = std::getenv("EO_SEEKER_NO_DISPLAY")) {
        if (std::string(noDisplayEnv) == "1") showGui = false;
    }

    // 0. 이 시점부터의 모든 콘솔 출력을 로그 파일에도 자동 저장 (반드시 가장 먼저 생성)
    FileLogger file_logger(argc, argv);

    // [안전 종료] Ctrl+C / kill 시에도 정상 종료 경로(소멸자)를 타도록 핸들러 등록
    std::signal(SIGINT, onStopSignal);
    std::signal(SIGTERM, onStopSignal);

    std::cout << "[Config] GUI 실시간 표시: " << (showGui ? "ON" : "OFF (EO_SEEKER_NO_DISPLAY=1)") << std::endl;
    // [EO-39] OpenBLAS는 시작 시점에 OPENBLAS_NUM_THREADS를 읽으므로 코드에서 바꿀 수 없다.
    // 누락 시 멀티스레드로 돌아가 p95·지터가 악화되므로(EO-39 실측) 시작 시 경고만 출력한다.
    {
        const char* blasThreads = std::getenv("OPENBLAS_NUM_THREADS");
        if (!blasThreads || std::string(blasThreads) != "1") {
            std::cerr << "[Config][WARN] OPENBLAS_NUM_THREADS=1 미설정 (현재: "
                      << (blasThreads ? blasThreads : "unset")
                      << ") - 처리시간·지터가 기준선과 달라질 수 있음 (EO-39)" << std::endl;
        }
    }

    // [Metrics] 프레임별 구간(read/preprocess/track/control/servo/visualize) 소요시간을
    // CSV로 기록한다 (콘솔의 [Timing] 요약과 별개로, 세션 종료 후 정밀 분석용).
    // FileLogger와 동일한 이름 규칙(같은 커밋 해시/순번/영상이름)을 재사용해서
    // 로그 파일과 CSV 파일이 항상 짝을 이루도록 한다.
    std::filesystem::path metrics_csv_path =
        std::filesystem::path(file_logger.logPath()).replace_extension(".csv");
    std::ofstream metrics_csv(metrics_csv_path);
    if (metrics_csv.is_open()) {
        // [Metrics] track_ms 세부 구간(KCF 코어 / 업스케일 리사이즈 / NCC+ORB 검증 / 30프레임
        // 주기 재추출) 컬럼 추가. TRACK 상태가 아닌 프레임에서는 전부 0으로 채워진다.
        metrics_csv << "frame,fsm_state,read_ms,preprocess_ms,track_ms,track_kcf_ms,track_resize_ms,track_verify_ms,track_periodic_ms,track_is_upscaled,control_ms,servo_ms,visualize_ms,total_ms,reacquire_frames,bbox_x,bbox_y,bbox_w,bbox_h,kcf_scale,kcf_patch_w,kcf_patch_h,kcf_x,kcf_y,conf,exec_state,read_interval_ms,t_ms,sp_x,sp_y,est_x,est_y,pan_cmd,tilt_cmd,kp,cap_pan,cap_tilt,ctrl_mode,raw_ncc,cand_x,cand_y,cand_w,cand_h,los_pan,los_tilt,los_rate_pan,los_rate_tilt\n";
        // [Metrics] (코드 리뷰 3·4번) 기존 컬럼 위치·의미는 그대로 두고 끝에 추가한다.
        //   fsm_state        : 이번 프레임 처리 "후" 상태 (기존 정의, 기존 결과와 비교용)
        //   exec_state       : 이번 프레임에서 실제로 "실행한" 처리의 상태 (switch 진입 시점)
        //                      예) REACQUIRE 검증 성공 프레임 = exec REACQUIRE / fsm TRACK
        //   read_interval_ms : 직전 프레임 read() 반환 시각과의 간격 (라이브 드롭 분석용)
        // [Metrics] (코드 리뷰 7번) 폐루프 지표용 컬럼. 계단 응답(지연·오버슈트·정착 시간) 분석에 사용.
        //   t_ms             : 세션 시작 후 read() 반환 시각 (ms, 계단 응답 시간축)
        //   sp_x, sp_y       : 이번 프레임의 조준점 (기본 화면 중심, 계단 시험 시 이동)
        //   est_x, est_y     : 제어기에 실제로 들어간 표적 위치 (estimated_pos)
        //   pan_cmd, tilt_cmd: 이번 프레임에 서보로 보낸 명령각 (도)
        //   kp               : 이번 실행의 P 게인 (실행 조건 추적용)
        //   cap_pan, cap_tilt: 이 프레임 촬영 시점의 지향각 추정 (명령 이력 기준, LOS 모드 분석용)
        //   ctrl_mode        : los / legacy
        // [Metrics] 재획득 기준값 분석용 컬럼. REACQUIRE 검증을 실행한 프레임에만 값, 그 외 -1.
        //   raw_ncc          : 후보의 재매핑 전 원시 NCC (현재 판정 0.60 ≈ 원시 0.39)
        //   cand_x..cand_h   : 검증한 후보 박스 (탈락한 후보도 GT와 비교해 진짜/가짜를 가르기 위해 기록)
        // [Metrics] 시선각 출력 (EO-29, FR-12). 서보 명령각 기반 추정치.
        //   los_pan, los_tilt           : 촬영 시점 지향각 + atan((추정 위치 - 영상 중심) / f) (°).
        //                                 라이브 실행의 TRACK·LOST·REACQUIRE 프레임만, 그 외(파일 재생·SEARCH)는 nan
        //   los_rate_pan, los_rate_tilt : LOS 모드 Kalman world 속도 ÷ k (°/s). legacy 모드는 Kalman이 화면 좌표라 nan
        std::cout << "[Metrics] 프레임별 타이밍 CSV 저장 경로: " << metrics_csv_path.string() << std::endl;
    } else {
        std::cerr << "[Metrics] 타이밍 CSV 파일을 열 수 없습니다: " << metrics_csv_path.string() << std::endl;
    }

    // [디버그] 파이프라인 중간 이미지 저장 폴더 준비.
    // AcquisitionManager/Tracker 등 다른 모듈에서도 이 폴더에 저장하므로 가장 먼저 생성해둔다.
    if (DebugConfig::kEnableImageDump) {
        std::error_code dbg_ec;
        std::filesystem::create_directories(DebugConfig::kDebugImageDir, dbg_ec);
    }

    // 1. 모듈 객체 생성
    VideoInput video_input;
    Preprocessor preprocessor;
    AcquisitionManager acq_manager;
    Tracker tracker;
    StateEstimator state_estimator;
    FsmModule fsm;
    // Kp 0.02 → 0.01 (2026-12-13 계단 응답 시험: 0.005 느림·오버슈트 12%, 0.01 수렴, 0.02 발산·LOST).
    // 프레임당 단위 임시값. 지연 보상 구조(C단계)에서 실측 지연 기반으로 다시 설계한다.
    ControlCommand control_command(0.01, 0.01, 0.002, 0.002);
    ServoOutput servo_output;  // 기본값: 팬/틸트 캘리브레이션된 AxisConfig (hardware_output/ServoOutput.hpp)
    // 제어기 출력 한계를 서보의 실제 가동 범위(tick 한계에서 역산한 각도)와 일치시킨다.
    // 서로 다르면 제어기가 한계를 넘어 각도를 계속 누적(windup)해서, 표적이 반대로 움직일 때 반응이 늦어진다.
    control_command.setOutputLimits(servo_output.panMinAngle(), servo_output.panMaxAngle(),
                                    servo_output.tiltMinAngle(), servo_output.tiltMaxAngle());

    // [시험] 임시 게인·계단 응답 시험 모드 (서보 오버슈트 분석, 지연·응답 실측용)
    //   EO_SEEKER_KP=0.01     : Pan/Tilt P 게인 임시 변경 (재빌드 없이 시험, 기본 0.02)
    //   EO_SEEKER_STEP_PX=60  : 세션 시작 STEP_AT_S초 후 조준점을 Pan 방향으로 +N px 이동 (기본 0 = 끔)
    //   EO_SEEKER_STEP_AT_S=5 : 조준점 이동 시각(초, 기본 5)
    // 표적을 손으로 옮기지 않고 조준점을 정해진 시각에 옮기므로 같은 조건을 반복 측정할 수 있다.
    if (const char* kpEnv = std::getenv("EO_SEEKER_KP")) {
        const double kp = std::atof(kpEnv);
        if (kp > 0.0) {
            control_command.setPGains(kp, kp);
            std::cout << "[Control] EO_SEEKER_KP 적용: Kp = " << kp << std::endl;
        }
    }
    double step_px   = 0.0;
    double step_at_s = 5.0;
    if (const char* e = std::getenv("EO_SEEKER_STEP_PX"))   step_px   = std::atof(e);
    if (const char* e = std::getenv("EO_SEEKER_STEP_AT_S")) step_at_s = std::atof(e);
    bool step_applied = false;

    // 회전 속도 제한 (기본 20°/s). 빠른 회전 → 모션 블러 → KCF 실패를 막기 위한 것 (오버슈트 근본 해결은 지연 보상).
    //   EO_SEEKER_RATE_DPS=30 : 제한값 변경 (0 = 미적용)
    double rate_dps = 20.0;
    if (const char* e = std::getenv("EO_SEEKER_RATE_DPS")) rate_dps = std::atof(e);
    control_command.setRateLimit(rate_dps);
    std::cout << "[Control] Kp = " << control_command.kpX() << ", 회전 속도 제한 = " << rate_dps << "°/s" << std::endl;

    // [시험] 개루프 계단 (지연·px/° 측정): STEP_AT_S초에 제어를 멈추고 Pan을 +N°로 한 번 명령한 뒤 유지.
    //   EO_SEEKER_OPENLOOP_DEG=3 : Pan +3° (설정하면 조준점 계단 STEP_PX는 무시)
    // 명령 시각 → 화면 속 표적이 움직이기 시작한 시각 = 순수 지연, 최종 이동 px ÷ N° = px/°
    double openloop_deg = 0.0;
    if (const char* e = std::getenv("EO_SEEKER_OPENLOOP_DEG")) openloop_deg = std::atof(e);
    bool         openloop_active = false;
    ServoCommand openloop_cmd{90.0, 90.0};
    ServoCommand last_cmd{90.0, 90.0};
    if (openloop_deg != 0.0) {
        step_px = 0.0;
        std::cout << "[OpenLoop] 개루프 계단 시험: " << step_at_s << "초 후 Pan +" << openloop_deg << "° 고정" << std::endl;
    } else if (step_px != 0.0) {
        std::cout << "[Step] 계단 응답 시험: " << step_at_s << "초 후 조준점 Pan +" << step_px << "px" << std::endl;
    }

    // 2. 영상 소스 열기: 인자로 영상 경로가 주어지면 파일 재생, 없으면 라이브 카메라
    bool useFile = (argc > 1);

    // [LOS 모드] 서보 자기 회전 보상 + 지연 보상 (라이브 카메라 전용)
    //   화면 좌표 x를 "지향각 보상 좌표" world_x = x + k·(촬영 시점 Pan)로 바꿔 Kalman·제어에 사용한다.
    //   서보가 돌아도 정지 표적의 world 좌표는 변하지 않으므로 ① Kalman이 서보 회전을 표적 속도로 착각하지 않고
    //   ② 촬영 시점 각도를 쓰므로 지연 동안 같은 오차를 반복 보정하지 않는다.
    //   부호: Pan +1° → 화면 표적 x가 약 k px 감소 (개루프 실측: +3° → −46~−52px). Tilt도 같은 부호로 가정.
    //   근사: 작은 각도 선형 근사(x ≈ k·θ). #12 캘리브레이션 후 atan(px/f)로 교체 가능.
    //   EO_SEEKER_CTRL=legacy     : 기존 픽셀 증분 제어 (A/B 비교용)
    //   EO_SEEKER_PX_PER_DEG=16   : 서보 1°당 화면 이동 px (개루프 실측 15.3~17.4)
    //   EO_SEEKER_DELAY_MS=110    : 명령 → 화면 반영 지연 (개루프 실측 99~136ms)
    //   EO_SEEKER_LOS_GAIN=4      : 목표각 추종 이득 (1/s)
    // 파일 재생 모드는 카메라가 실제로 돌지 않으므로 보상하지 않는다(k=0) → 녹화 영상 벤치 결과는 기존과 동일.
    bool   los_mode     = !useFile;
    double px_per_deg   = 16.0;
    double los_delay_ms = 110.0;
    double los_gain     = 4.0;
    if (const char* e = std::getenv("EO_SEEKER_CTRL"))         if (std::string(e) == "legacy") los_mode = false;
    if (const char* e = std::getenv("EO_SEEKER_PX_PER_DEG"))   px_per_deg   = std::atof(e);
    if (const char* e = std::getenv("EO_SEEKER_DELAY_MS"))     los_delay_ms = std::atof(e);
    if (const char* e = std::getenv("EO_SEEKER_LOS_GAIN"))     los_gain     = std::atof(e);
    // [시선각 출력, EO-29] 초점거리(px). 12/16 간이 실측 959px (A4 거리별, 640×480 GStreamer 경로)
    //   EO_SEEKER_FOCAL_PX=959 : 시선각 = 촬영 시점 지향각 + atan((화면 좌표 - 영상 중심) / f)
    double focal_px = 959.0;
    if (const char* e = std::getenv("EO_SEEKER_FOCAL_PX")) focal_px = std::atof(e);
    const double k_comp = los_mode ? px_per_deg : 0.0;   // 좌표 보상 계수 (legacy·파일 모드는 0 = 보상 없음)
    control_command.setPixelsPerDegree(px_per_deg);
    control_command.setLosGain(los_gain);
    std::cout << "[LOS] 초점거리 f = " << focal_px << "px (시선각 출력은 라이브 실행만)" << std::endl;
    std::cout << "[Control] 모드: " << (los_mode ? "LOS (지향각 보상 + 지연 보상)" : "legacy (픽셀 증분)")
              << (los_mode ? ", px/° = " + std::to_string(px_per_deg) + ", 지연 = " + std::to_string(los_delay_ms)
                             + "ms, 이득 = " + std::to_string(los_gain) + "/s" : std::string())
              << std::endl;

    // 서보 명령 이력: 프레임 촬영 시점의 지향각을 찾기 위해 (시각 ms, Pan, Tilt)를 보관
    struct CmdStamp { double t_ms; double pan; double tilt; };
    std::deque<CmdStamp> cmd_hist;
    auto nowMs = []() {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
    };
    // 시각 t_ms에 서보로 나가 있던 명령 (그보다 오래된 기록이 없으면 시작 시 중립 90°)
    auto angleAt = [&](double t_ms) -> ServoCommand {
        for (auto it = cmd_hist.rbegin(); it != cmd_hist.rend(); ++it) {
            if (it->t_ms <= t_ms) return ServoCommand{it->pan, it->tilt};
        }
        return ServoCommand{90.0, 90.0};
    };
    auto toWorld = [&](const cv::Point2f& p, const ServoCommand& cap) {
        return cv::Point2f(p.x + static_cast<float>(k_comp * cap.pan_cmd), p.y + static_cast<float>(k_comp * cap.tilt_cmd));
    };
    auto toImage = [&](const cv::Point2f& w, const ServoCommand& cap) {
        return cv::Point2f(w.x - static_cast<float>(k_comp * cap.pan_cmd), w.y - static_cast<float>(k_comp * cap.tilt_cmd));
    };
    bool opened  = useFile ? video_input.openFile(argv[1]) : video_input.open(0);

    if (!opened) {
        std::cerr << "[Error] " << (useFile ? "영상 파일을 열 수 없습니다: " + std::string(argv[1])
                                             : "카메라를 열 수 없습니다.")
                  << std::endl;
        return -1;
    }

    std::cout << "=== EO Seeker 실행 (" << (useFile ? "파일 재생: " + std::string(argv[1]) : "라이브 카메라")
              << ") ===" << std::endl;

    Frame current_frame;
    cv::Rect target_box;

    // 3. 초기 ROI 설정을 위한 프레임 획득
    if (video_input.read(current_frame)) {
        // 좌표 4개(x y w h)가 함께 주어지면 마우스 선택 없이 고정 ROI 사용 (최우선)
        cv::Rect presetBox;
        if (argc > 5) {
            target_box = cv::Rect(std::stoi(argv[2]), std::stoi(argv[3]),
                                   std::stoi(argv[4]), std::stoi(argv[5]));
            std::cout << "[Init] 고정 ROI 사용 (커맨드라인 인자): " << target_box << std::endl;
        } else if (useFile && tryLoadRoiPreset(argv[1], presetBox)) {
            // 커맨드라인 좌표가 없으면, 같은 이름의 .roi 프리셋 파일을 시도
            target_box = presetBox;
        } else {
            target_box = cv::selectROI("Original & Tracking", current_frame.image, false);

            // 영상 파일 모드에서 마우스로 처음 선택한 경우, 다음부터 재사용할 수 있도록 자동 저장
            if (useFile && target_box.width > 0 && target_box.height > 0) {
                saveRoiPreset(argv[1], target_box);
            }
        }

        if (target_box.width > 0 && target_box.height > 0) {
            /*tracker 초기화 및 초기 표적 등록*/
            // 이미지 경계 안전 처리
            cv::Rect img_rect(0, 0, current_frame.width, current_frame.height);
            target_box = target_box & img_rect;

            // 최초 프레임에 대해서도 전처리 수행
            cv::Mat initial_processed_img;
            if (!preprocessor.process(current_frame, initial_processed_img)) {
                std::cerr << "[Error] 최초 프레임 전처리 실패!" << std::endl;
                return -1;
            }

            // 표적 모델 등록 (이미지 조각 전달)
            cv::Mat roiImg = initial_processed_img(target_box);
            acq_manager.setTargetModel(roiImg);

            if (!tracker.init(initial_processed_img, target_box,
                              acq_manager.getTargetTemplate(), acq_manager.getTargetDescriptors())) {
                std::cerr << "[Error] Tracker 초기화 실패!" << std::endl;
                return -1;
            }

            // [워밍업] KCF FFT 플랜 / ORB 검출기 내부 캐시를 세션 타이머 시작 전에 미리 예열
            // 동일한 정지 이미지로만 반복 실행하므로 실제 추적 결과에는 영향 없음 (1회성 초기화 비용을 세션 통계에서 분리하기 위함)
            {
                auto warmup_start = std::chrono::steady_clock::now();
                std::cout << "[Warm-up] 초기화 캐시 예열 중..." << std::endl;
                for (int i = 0; i < 6; ++i) {
                    tracker.update(initial_processed_img, acq_manager.getTargetTemplate(), acq_manager.getTargetDescriptors());
                }
                // 예열 중 누적된 프레임 카운터/신뢰도 상태를 깨끗하게 리셋 (실제 세션은 항상 동일한 초기 상태에서 시작)
                tracker.init(initial_processed_img, target_box,
                             acq_manager.getTargetTemplate(), acq_manager.getTargetDescriptors());
                double warmup_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - warmup_start).count();
                std::cout << "[Warm-up] 완료 (" << std::fixed << std::setprecision(0) << warmup_ms
                          << "ms, 세션 통계에서 제외됨)" << std::endl;
            }

            // 예열 후 새 프레임을 다시 읽어 실제 세션 시작 시점 기준으로 삼음 (세션 타이머가 워밍업 비용을 포함하지 않도록)
            if (!video_input.read(current_frame)) {
                std::cerr << "[Error] 예열 후 프레임을 읽어올 수 없습니다." << std::endl;
                return -1;
            }

            /*칼만 필터 초기화*/
            cv::Point2f kcf_center(target_box.x + target_box.width / 2.0f, target_box.y + target_box.height / 2.0f);
            // 칼만 필터 초기화 (LOS 모드: 지향각 보상 좌표, 시작 시 서보는 중립 90°)
            state_estimator.initialize(toWorld(kcf_center, angleAt(current_frame.read_time_ms - los_delay_ms)));

            fsm.setTargetBox(target_box);
            fsm.forceSetState(FSMState::TRACK); // 초기 상태 설정

            std::cout << "[Init] Target & Tracker Registered!" << std::endl;
            std::cout << "Initial Target Box info: \"" << target_box.x << "\", \"" << target_box.y << "\", \"" << target_box.width << "\", \"" << target_box.height << "\"" << std::endl;
        }
    } else {
        std::cout << "[Error] 초기 프레임을 읽어올 수 없습니다." << std::endl;
        return -1;
    }

    // 2. 루프 시작
    double last_timestamp_ms = current_frame.timestamp_ms;
    double session_start_ms  = current_frame.timestamp_ms; // 상대 시각 기준점

    // 세션 통계 변수
    int   stat_track_frames      = 0;
    int   stat_lost_count        = 0;
    int   stat_reacquire_success = 0;
    int   stat_reacquire_fail    = 0;
    bool        search_logged = false;
    // SEARCH 전체 화면 탐색 주기. 3 → 2로 재설정 (코드 리뷰 1번 후속):
    // N=3에서 complex_01 track_ratio 0.42→0.19, 재획득 14→5회. 수정 전 재획득 14건은 육안 검증 결과 모두 실제 표적.
    constexpr int kSearchEveryN = 2;
    int search_frame_counter = 0;

    std::string exit_reason   = "EOF";   
    FSMState prev_fsm_state      = FSMState::TRACK;

    // [Metrics] LOST 진입 시점의 프레임 번호. REACQUIRE 성공 시점과의 차이로
    // "재획득까지 걸린 프레임 수"를 계산하기 위함. 아직 LOST가 발생하지 않았으면 -1.
    long long lost_start_frame = -1;

    // FPS 계산용
    double  current_fps  = 0.0;
    auto    fps_ref_wall       = std::chrono::steady_clock::now();
    auto    session_start_wall = std::chrono::steady_clock::now();

    // [진단용] 카메라 대기 시간 vs 처리(추적+FSM+표시) 시간 분리 계측
    double accum_read_ms    = 0.0;
    double accum_process_ms = 0.0;
    auto   t_after_read     = std::chrono::steady_clock::now();

    cv::Point2f estimated_pos(0, 0);
    cv::Point2f estimated_vel(0,0);

    // [Metrics] (코드 리뷰 4번) 라이브 드롭률 추정용. 기준점은 루프 직전에 읽은 세션 시작 프레임.
    const double drop_ref_read_ms  = current_frame.read_time_ms;
    double       prev_read_time_ms = current_frame.read_time_ms;
    long long    frames_read       = 1; // 세션 시작 프레임 포함

    while (!g_stop_signal) {
        auto t_read_start = std::chrono::steady_clock::now();
        if (!video_input.read(current_frame)) {
            exit_reason = useFile ? "EOF" : "CAMERA_READ_FAIL";
            break;
        }
        t_after_read = std::chrono::steady_clock::now();
        ++frames_read;
        const double read_interval_ms = current_frame.read_time_ms - prev_read_time_ms;
        prev_read_time_ms = current_frame.read_time_ms;
        accum_read_ms += std::chrono::duration<double, std::milli>(t_after_read - t_read_start).count();

        // --- 칼만 필터 예측 수행 ---
        if (last_timestamp_ms == 0.0) {
            last_timestamp_ms = current_frame.timestamp_ms;
        }
        double dt = (current_frame.timestamp_ms - last_timestamp_ms) / 1000.0; // ms -> s
        last_timestamp_ms = current_frame.timestamp_ms;

        if (dt <= 0.0) dt = 0.033; // 프레임 간격이 비정상적으로 짧거나 없는 경우 기본값(30fps) 사용

        // 이 프레임을 촬영할 때의 지향각 (명령 이력에서 지연만큼 이전 값). legacy·파일 모드에서는 k_comp = 0이라 영향 없음
        const ServoCommand cap = angleAt(current_frame.read_time_ms - los_delay_ms);

        // 칼만 필터 예측 단계 선행 (매 프레임 무조건 먼저 수행). 내부 상태는 world 좌표 → 화면 좌표로 변환해 사용
        cv::Point2f predicted_pos = toImage(state_estimator.predict(dt), cap);

        bool isFound = false;
        float conf = 0.0f;

        // --- 전처리 수행: 컬러 프레임 받아서 흑백 메트릭스 생성
        cv::Mat processed_img;
        if (!preprocessor.process(current_frame, processed_img)) {
            std::cout <<"[Warning] 프레임 전처리에 실패했습니다. 다음 프레임으로 넘어갑니다." << std::endl;

            if (current_frame.image.channels() == 3){
                cv::cvtColor(current_frame.image, processed_img, cv::COLOR_BGR2GRAY);
            } else {
                processed_img = current_frame.image.clone();
            }
        }
        auto t_after_preprocess = std::chrono::steady_clock::now();

        // [디버그] 전처리 결과(흑백 변환 후 이미지)를 10프레임마다 저장.
        // 노출/블러/색공간 문제로 인해 이후 단계(ORB, NCC)가 나빠지는 건 아닌지 확인용.
        if (DebugConfig::kEnableImageDump && current_frame.frame_count % 10 == 0) {
            cv::imwrite(DebugConfig::kDebugImageDir + "preprocessed_f" + std::to_string(current_frame.frame_count) + ".png",
                        processed_img);
        }

        // [Metrics] 이번 프레임에서 REACQUIRE가 성공해 재획득까지 걸린 프레임 수.
        // 해당 없으면 -1 (CSV에는 성공한 프레임 줄에서만 값이 채워짐).
        long long reacquire_frames_this_row = -1;

        // [Metrics] KCF가 확정한 표적 박스. TRACK에서 추적이 채택된 프레임만 채우고, 그 외는 -1.
        cv::Rect csv_bbox(-1, -1, -1, -1);
        cv::Rect csv_kcf_bbox(-1, -1, -1, -1); // 채택 여부와 무관한 KCF 원출력 (TRACK에서 success일 때)
        // [Metrics] REACQUIRE 검증 후보의 원시 NCC와 박스. 검증을 실행한 프레임만 채우고, 그 외는 -1.
        float csv_raw_ncc = -1.0f;
        cv::Rect csv_cand_box(-1, -1, -1, -1);

        // [Metrics] track_ms 세부 구간. TRACK 케이스에서만 채워지고, 그 외 상태(LOST/REACQUIRE)의
        // 프레임에서는 0으로 CSV에 남는다 (해당 없음을 의미).
        double track_kcf_ms      = 0.0;
        double track_resize_ms   = 0.0;
        double track_verify_ms   = 0.0;
        double track_periodic_ms = 0.0;
        int    track_is_upscaled = 0;
        // [Metrics] EO-33/EO-5: KCF 배율·FFT 패치 크기. TRACK 외 프레임은 0.
        float  track_kcf_scale   = 0.0f;
        int    track_kcf_patch_w = 0;
        int    track_kcf_patch_h = 0;

        // [Metrics] (코드 리뷰 3번) 이번 프레임에서 실제로 실행하는 처리의 상태.
        // fsm.update() 이후의 상태(fsm_state)와 달리, 처리시간 집계를 "실행한 일" 기준으로 나눌 수 있다.
        const std::string exec_state = fsm.getStateString();

        /* FSM 제어부: 현재 상태에 따른 행동 제어 및 조건 처리 */
        switch (fsm.getCurrentState()) {

            case FSMState::TRACK: {
                // KCF 추적 수행
                // [재수정] 원본 고정 스냅샷(getOriginalTemplate/getOriginalDescriptors)과만
                // 비교하도록 했던 이전 변경을 되돌린다. 표적이 회전/드리프트하지 않아도
                // 빠른 이동으로 인한 모션 블러만으로 원본(정지 상태, 또렷함)과의 NCC 유사도가
                // 떨어지면서 KCF는 정상 추적 중(success=true)인데도 conf가 0으로 붕괴해
                // LOST로 잘못 전이되는 문제가 실측(로그+디버그 프레임)으로 확인됐다.
                // 드리프트 방지는 AcquisitionManager::isStillSimilarToOriginal이
                // (updateTargetModel 갱신을 허용할지 판단할 때) 원본과의 유사도를 여전히
                // 검증하므로, conf 계산까지 원본 고정 비교로 이중으로 엄격하게 걸 필요는 없다.
                // conf는 "최근 갱신된(=최근 흐려진 정도까지 반영된) 템플릿"과 비교해
                // 자세/블러 변화에는 관대하되, 갱신 자체는 원본 anchor 검증을 통과한 것만
                // 반영되므로 드리프트 방지 효과는 유지된다.
                Tracker::TrackingResult res = tracker.update(processed_img,
                acq_manager.getTargetTemplate(), acq_manager.getTargetDescriptors());
                isFound = res.success;
                if (res.success) csv_kcf_bbox = res.bbox;

                // [Metrics] Tracker::update()가 세분화해 돌려준 구간별 소요시간을 CSV용으로 보관
                track_kcf_ms      = res.kcf_core_ms;
                track_resize_ms   = res.resize_ms;
                track_verify_ms   = res.verify_ms;
                track_periodic_ms = res.periodic_ms;
                track_is_upscaled = res.is_upscaled ? 1 : 0;
                track_kcf_scale   = res.kcf_scale;
                track_kcf_patch_w = res.kcf_patch_w;
                track_kcf_patch_h = res.kcf_patch_h;

                conf = tracker.getConfidence();

                if (isFound && conf >= 0.40) {
                    if (res.needTemplateUpdate) {
                        acq_manager.updateTargetModel(res.newTemplate, res.newDescriptors);
                    }

                    // 추적 성공 시 -> 칼만 필터 보정 및 타겟 박스 확정
                    cv::Point2f kcf_center(res.bbox.x + res.bbox.width / 2.0f,
                                           res.bbox.y + res.bbox.height / 2.0f);

                    cv::Point2f kalman_corrected_pos = toImage(state_estimator.update(toWorld(kcf_center, cap)), cap);
                    // [검증용] 플래그가 켜져 있으면 칼만 보정값 대신 KCF 원시 좌표를 그대로 사용.
                    // state_estimator.update()는 그대로 호출해 내부 속도 추정 등은 계속 정상 갱신됨.
                    estimated_pos = DEBUG_USE_RAW_KCF_POS ? kcf_center : kalman_corrected_pos;
                    estimated_vel = state_estimator.getEstimatedVelocity();

                    fsm.setTargetBox(res.bbox);
                    csv_bbox = res.bbox;
                } else{
                    // 추적 실패 시 임시 관성 유지 처리
                    estimated_pos = predicted_pos;
                    estimated_vel = state_estimator.getEstimatedVelocity(); // 예측 단계에서 이미 속도는 계산되어 있음
                }
                break;
            }

            case FSMState::LOST: {
                // LOST 상태에서 KCF 구동하지 않고, 칼만 필터의 관성 위치로 박스 외형만 진행 (Coast Tracking)
                estimated_pos = predicted_pos;
                estimated_vel = state_estimator.getEstimatedVelocity();

                cv::Rect coast_box(estimated_pos.x - target_box.width / 2.0f,
                                   estimated_pos.y - target_box.height / 2.0f,
                                   target_box.width, target_box.height);

                cv::Rect safe_coast_box = coast_box & cv::Rect(0, 0, current_frame.width, current_frame.height);
                fsm.setTargetBox(coast_box & cv::Rect(0, 0, current_frame.width, current_frame.height));

                // 이진화 윤곽선 매칭을 이용한 고속 후보 탐색
                cv::Rect candidateBox;

                std::cout << "DEBUG 1: LOST 상태에서 후보 탐색 시작. 예측 위치 중심: (" << static_cast<int>(estimated_pos.x) << ", " << static_cast<int>(estimated_pos.y) << ")" << std::endl;
                bool foundCandidate = acq_manager.detectCandidateInPredictArea(
                    processed_img,            // 1. 전처리 모듈이 만든 흑백 영상
                    safe_coast_box,           // 2. 칼만이 예측한 안전 영역 사각형
                    fsm.getSearchWindowSize(), // 3. FSM 내부 알고리즘이 결정한 동적 윈도우 크기 (80 또는 160)
                    candidateBox              // 4. [출력] 새로 찾아낸 후보 좌표를 받아올 변수
                );

                std::cout << "DEBUG 2: 후보 탐색 결과 = " << (foundCandidate ? "발견" : "미발견") << std::endl;

                if (foundCandidate) {
                    // 후보 발견된 경우 다음 프레임에 REACQUIRE 상태에서 검증하기 위해 플래그 설정
                    isFound = true; // 현재 프레임에서는 아직 KCF 구동하지 않음
                    conf = 0.0f; // 임시 합격 커트라인 점수를 주어 FSM의 update 스위치 동작

                    fsm.setTargetBox(candidateBox);
                } else {
                    isFound = false;
                    conf = 0.0f;
                }
                break;
            }

            case FSMState::REACQUIRE: {
                estimated_pos = predicted_pos;
                estimated_vel = state_estimator.getEstimatedVelocity();

                cv::Rect tempBox = fsm.getTargetBox(); //LOST에서 전달된 최종 관성 박스
                tempBox = tempBox & cv::Rect(0, 0, current_frame.width, current_frame.height); // 이미지 경계 안전 처리

                cv::Mat candidateROI = processed_img(tempBox); // 후보 영역 이미지 조각 추출

                // [디버그] REACQUIRE 검증 대상 후보 이미지 저장.
                // 실제로 표적을 담고 있는 영역인지, 아니면 배경/노이즈를 표적으로 착각한 건지 확인용.
                if (DebugConfig::kEnableImageDump) {
                    cv::imwrite(DebugConfig::kDebugImageDir + "reacquire_candidate_f" + std::to_string(current_frame.frame_count) + ".png",
                                candidateROI);
                }

                float v_score = tracker.verifyCandidate(candidateROI, acq_manager.getTargetDescriptors(),
                                                        acq_manager.getTargetTemplate()); // 후보 검증 수행 (KCF 기반)
                csv_raw_ncc = tracker.getLastRawNcc(); // verifyCandidate 직후에 읽어야 이 후보의 값이다
                csv_cand_box = tempBox;
                std::cout << "DEBUG: 후보 검증 점수 = " << v_score << " (원시 NCC " << csv_raw_ncc << ")" << std::endl;

                if (v_score >= 0.60f) {
                    stat_reacquire_success++;
                    // [Metrics] LOST 진입 프레임이 기록되어 있으면, 재획득까지 걸린 프레임 수를 계산
                    if (lost_start_frame >= 0) {
                        reacquire_frames_this_row = current_frame.frame_count - lost_start_frame;
                        std::cout << "[Metrics] 재획득 성공: LOST 진입 후 " << reacquire_frames_this_row << "프레임 만에 재획득" << std::endl;
                        lost_start_frame = -1; // 다음 LOST를 위해 리셋
                    }
                    // 검증 통과 시 추적기 새 위치로 재부팅
                    // (코드 리뷰 2번) 최초 init·주기 reinit·매 프레임 update와 같은 입력(전처리된 흑백)을 써야 한다.
                    // 이전에는 컬러 원본(current_frame.image)을 넣어, KCF가 진짜 컬러로 학습을 시작한 뒤
                    // 다음 프레임부터 흑백→3채널 복사 입력으로 검출하는 입력 불일치가 있었다.
                    tracker.init(processed_img, tempBox, acq_manager.getTargetTemplate(), acq_manager.getTargetDescriptors());
                    cv::Point2f re_center(tempBox.x + tempBox.width / 2.0f, tempBox.y + tempBox.height / 2.0f);

                    // (코드 리뷰 8번) update가 아니라 initialize로 재초기화한다.
                    // LOST·SEARCH 동안 예측만 하며 남은 낡은 속도와 커진 공분산을 버리고, 새 위치·속도 0·P=I로 다시 시작.
                    // 속도 0인 이유: 놓치기 전 속도는 이미 끊긴 추적 구간의 값이고, (legacy 모드에서는) 서보 자기 회전이
                    // 섞인 값이라 재획득 직후 예측을 엉뚱한 방향으로 끌고 간다.
                    state_estimator.initialize(toWorld(re_center, cap));

                    // (서보 오버슈트 ①) 이 프레임의 제어 입력을 새로 찾은 위치로 설정한다.
                    // 이전에는 case 진입 시 넣은 predicted_pos(LOST·SEARCH 동안 등속으로 계속 밀려간 예측점)가
                    // 그대로 제어기에 들어가, 재획득 직후 서보가 엉뚱한 방향으로 크게 움직였다.
                    estimated_pos = re_center;

                    estimated_vel = state_estimator.getEstimatedVelocity(); // 보정된 속도 벡터 업데이트
                    // FSM 강제 복귀 처리용 플래그
                    isFound = true;
                    conf = v_score;
                }else {
                    stat_reacquire_fail++;
                    // 노이즈인 경우 FSM이 다음 프레임에서 SEARCH로 전이되도록 유도
                    isFound = false;
                    conf = 0.0f;
                }
                break;
            }
            case FSMState::SEARCH: {
                isFound = false;
                conf = 0.0f;
                if (acq_manager.getTargetTemplate().empty()) break;
                // (코드 리뷰 1번) 이전 식 `++c & kSearchEveryN != 0`은 `!=`가 먼저 계산되어 `c & 1`이 됐고,
                // 의도한 3프레임마다가 아니라 2프레임마다 탐색했다.
                if (++search_frame_counter % kSearchEveryN != 0) break;

                // 화면 중앙에 마지막 표적 크기 박스를 두고 창을 화면 크기만큼 → 전체 화면 탐색
                const int W = current_frame.width, H = current_frame.height;
                cv::Rect center_box(W / 2 - target_box.width / 2, H / 2 - target_box.height / 2,
                                    target_box.width, target_box.height);
                cv::Rect candidate;
                if (acq_manager.detectCandidateInPredictArea(processed_img, center_box,
                                                            std::max(W, H), candidate)) {
                    fsm.setTargetBox(candidate);   // 다음 프레임 REACQUIRE에서 ORB/NCC 검증
                    isFound = true;
                }
                break;
            }
        }
        auto t_after_track = std::chrono::steady_clock::now();

        fsm.update(current_frame, conf, isFound, estimated_vel); // FSM 상태 업데이트 (매 프레임마다 현재 프레임의 추적 성공 여부와 신뢰도 점수를 전달)

        // 세션 통계 수집
        if (fsm.getCurrentState() == FSMState::TRACK) stat_track_frames++;
        if (prev_fsm_state == FSMState::TRACK && fsm.getCurrentState() == FSMState::LOST) {
            stat_lost_count++;
            lost_start_frame = current_frame.frame_count; // [Metrics] 재획득 소요 프레임 계산용 시작점
        }
        prev_fsm_state = fsm.getCurrentState();

        // 제어 명령 생성 모듈 구동
        // 칼만 필터가 산출한 정밀 최적 중심 위치와 현재 시스템 상태 문자열 주입
        // [시험] 계단 응답: 정해진 시각에 조준점을 한 번 이동
        const double t_ms = current_frame.read_time_ms - drop_ref_read_ms;
        if (step_px != 0.0 && !step_applied && t_ms >= step_at_s * 1000.0) {
            control_command.setSetpoint(control_command.setpointX() + step_px, control_command.setpointY());
            step_applied = true;
            std::cout << "[Step] t=" << t_ms / 1000.0 << "s 조준점 이동 → ("
                      << control_command.setpointX() << ", " << control_command.setpointY()
                      << "), 상태 " << fsm.getStateString() << std::endl;
        }
        ServoCommand servo_cmd{};
        if (openloop_deg != 0.0 && t_ms >= step_at_s * 1000.0) {
            // [시험] 개루프: 제어기를 거치지 않고 고정 명령 유지
            if (!openloop_active) {
                openloop_cmd    = ServoCommand{last_cmd.pan_cmd + openloop_deg, last_cmd.tilt_cmd};
                openloop_active = true;
                std::cout << "[OpenLoop] t=" << t_ms / 1000.0 << "s Pan " << last_cmd.pan_cmd
                          << "° → " << openloop_cmd.pan_cmd << "°, 상태 " << fsm.getStateString() << std::endl;
            }
            servo_cmd = openloop_cmd;
        } else if (los_mode) {
            // 제어 입력도 world 좌표: 추정 위치(화면) + k·촬영 시점 각도
            const cv::Point2f world_est = toWorld(estimated_pos, cap);
            servo_cmd = control_command.calculateCommandLos(world_est.x, world_est.y, fsm.getStateString(), dt);
        } else {
            servo_cmd = control_command.calculateCommand(estimated_pos.x, estimated_pos.y, fsm.getStateString(), dt);
        }
        last_cmd = servo_cmd;
        // 명령 이력 기록 (2초 이전 기록은 정리, 최소 1개 유지)
        {
            const double now_ms = nowMs();
            cmd_hist.push_back(CmdStamp{now_ms, servo_cmd.pan_cmd, servo_cmd.tilt_cmd});
            while (cmd_hist.size() > 1 && cmd_hist.front().t_ms < now_ms - 2000.0) cmd_hist.pop_front();
        }
        auto t_after_control = std::chrono::steady_clock::now();

        servo_output.sendCommand(servo_cmd);
        auto t_after_servo = std::chrono::steady_clock::now();

        // FPS 계산 (10프레임마다 갱신)
        if (current_frame.frame_count % 10 == 0) {
            auto now_wall = std::chrono::steady_clock::now();
            double elapsed_10f = std::chrono::duration<double>(now_wall - fps_ref_wall).count();
            current_fps  = (elapsed_10f > 0.0) ? (10.0 / elapsed_10f) : 0.0;
            fps_ref_wall = now_wall;

            // [진단용] 최근 10프레임 평균 "카메라 대기 시간" vs "처리 시간" 출력
            std::cout << "[Timing] Camera Wait Avg: " << std::fixed << std::setprecision(2) << (accum_read_ms / 10.0)
                      << "ms | Processing Avg: " << (accum_process_ms / 10.0) << "ms (last 10 frames)" << std::endl;
            accum_read_ms    = 0.0;
            accum_process_ms = 0.0;
        }
        double rel_ts = current_frame.timestamp_ms - session_start_ms;

        if (fsm.getCurrentState() == FSMState::TRACK) {
            if (current_frame.frame_count % 10 == 0) {
                std::cout << "Frame: " << current_frame.frame_count
                  << " | [Tracking] Conf: " << std::fixed << std::setprecision(2) << conf
                  << " | FPS: " << std::fixed << std::setprecision(1) << current_fps
                  << " | TS: " << static_cast<int>(rel_ts) << "ms"
                  << " | Target Pos: (" << static_cast<int>(estimated_pos.x) << ", " << static_cast<int>(estimated_pos.y) << ")"
                  << " | [Servo Cmd] Pan: " << std::fixed << std::setprecision(2) << servo_cmd.pan_cmd
                  << " | Tilt: " << servo_cmd.tilt_cmd
                  << std::endl;
            }
        } else {
            std::cout << "Frame: " << current_frame.frame_count
                  << " | [State: " << fsm.getStateString() << "] Conf: " << std::fixed << std::setprecision(2) << conf
                  << " | TS: " << static_cast<int>(rel_ts) << "ms"
                  << " | Target Pos: (" << static_cast<int>(estimated_pos.x) << ", " << static_cast<int>(estimated_pos.y) << ")"
                  << " | [Servo Cmd] Pan: " << std::fixed << std::setprecision(2) << servo_cmd.pan_cmd
                  << " | Tilt: " << servo_cmd.tilt_cmd
                  << std::endl;
        }

        // [Step B] 시각화 준비
        cv::Mat display_img = current_frame.image.clone();

        // --- 실시간 모니터링 그래픽 시각화 ---
        cv::Rect final_draw_box = fsm.getTargetBox();
        if (fsm.getCurrentState() == FSMState::TRACK) {
            cv::rectangle(display_img, final_draw_box, cv::Scalar(0, 255, 0), 2);
            cv::putText(display_img, "STATE: TRACKING", cv::Point(15, 30), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
        } else if (fsm.getCurrentState() == FSMState::LOST || fsm.getCurrentState() == FSMState::REACQUIRE) {
            cv::circle(display_img, estimated_pos, 20, cv::Scalar(0, 0, 255), 2);
            cv::putText(display_img, "STATE: " +fsm.getStateString(), cv::Point(15, 30), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
        }

        // --- 최적 추정 위치 및 속도 벡터 화살표 추력 ---
        cv::circle(display_img, estimated_pos, 5, cv::Scalar(255, 0, 0), -1);
        cv::Point2f velocity_vector_end = estimated_pos + estimated_vel * 0.2f;
        cv::arrowedLine(display_img, estimated_pos, velocity_vector_end, cv::Scalar(255, 100, 0), 2);

        // [디버그] 칼만 보정 전 순수 예측 위치(predicted_pos)를 노란 점으로 별도 표시.
        // estimated_pos(파란 점, 보정값)와의 간격이 벌어질수록 예측이 실제 표적을 놓치고
        // 있다는 뜻이라, 탐색 반경/재획득 실패 원인을 눈으로 바로 판단하는 데 쓴다.
        cv::circle(display_img, predicted_pos, 4, cv::Scalar(0, 255, 255), -1);

            cv::putText(display_img, "F: " + std::to_string(current_frame.frame_count), cv::Point(current_frame.width - 100, 30), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);

        std::string cmd_text = "Pan Cmd: " + std::to_string(static_cast<int>(servo_cmd.pan_cmd)) +
                                " | Tilt Cmd: " + std::to_string(static_cast<int>(servo_cmd.tilt_cmd));
        cv::putText(display_img, cmd_text, cv::Point(15, current_frame.height - 20), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);

        cv::putText(display_img, "F: " + std::to_string(current_frame.frame_count), cv::Point(current_frame.width - 100, 30), cv::FONT_HERSHEY_SIMPLEX,
                        0.5, cv::Scalar(255, 255, 0), 1);

        // [헤드리스 모드] 실시간 GUI 창 갱신은 showGui일 때만 수행한다.
        // display_img 자체(그리기)는 GUI 여부와 무관하게 항상 계산해서, 아래 DebugConfig 덤프가
        // 화면 없이도 동일한 오버레이 이미지를 그대로 저장할 수 있게 한다.
        if (showGui) {
            cv::imshow("Tracking Test", display_img);
        }

        // [디버그] 최종 오버레이 프레임(bbox, FSM 상태, 추정/예측 위치)을 10프레임마다 저장.
        // 전체 파이프라인이 그 순간 실제로 뭘 보고 있었는지 최종 확인용.
        if (DebugConfig::kEnableImageDump && current_frame.frame_count % 10 == 0) {
            cv::imwrite(DebugConfig::kDebugImageDir + "final_overlay_f" + std::to_string(current_frame.frame_count) + ".png",
                        display_img);
        }

        // [헤드리스 모드] GUI 창이 없는 상태에서 cv::waitKey를 호출하면 불필요하게 대기하거나
        // 에러가 날 수 있으므로 showGui일 때만 ESC 입력을 확인한다. 헤드리스 모드에서는
        // 영상 파일이 끝나면(video_input.read 실패) 위쪽 루프 조건에서 자동으로 종료된다.
        if (showGui) {
            if (cv::waitKey(1) == 27) { exit_reason = "ESC"; break; } // ESC 누르면 수동 안전 종료
        }
        auto t_after_visualize = std::chrono::steady_clock::now();

        // [Metrics] 구간별 소요시간을 CSV 한 줄로 기록
        // [시선각 출력, EO-29] 이번 프레임 처리 결과(estimated_pos·estimated_vel)와 촬영 시점 지향각(cap)으로 계산
        const double kNaN = std::numeric_limits<double>::quiet_NaN();
        double los_pan = kNaN, los_tilt = kNaN, los_rate_pan = kNaN, los_rate_tilt = kNaN;
        if (!useFile && exec_state != "SEARCH") {
            los_pan  = losgeom::losAngleDeg(cap.pan_cmd,  estimated_pos.x, current_frame.width  / 2.0, focal_px);
            los_tilt = losgeom::losAngleDeg(cap.tilt_cmd, estimated_pos.y, current_frame.height / 2.0, focal_px);
            if (los_mode) {
                los_rate_pan  = losgeom::losRateDegPerSec(estimated_vel.x, px_per_deg);
                los_rate_tilt = losgeom::losRateDegPerSec(estimated_vel.y, px_per_deg);
            }
        }

        if (metrics_csv.is_open()) {
            auto ms = [](const std::chrono::steady_clock::time_point& a,
                         const std::chrono::steady_clock::time_point& b) {
                return std::chrono::duration<double, std::milli>(b - a).count();
            };
            metrics_csv << current_frame.frame_count << ","
                        << fsm.getStateString() << ","
                        << ms(t_read_start, t_after_read) << ","
                        << ms(t_after_read, t_after_preprocess) << ","
                        << ms(t_after_preprocess, t_after_track) << ","
                        << track_kcf_ms << ","
                        << track_resize_ms << ","
                        << track_verify_ms << ","
                        << track_periodic_ms << ","
                        << track_is_upscaled << ","
                        << ms(t_after_track, t_after_control) << ","
                        << ms(t_after_control, t_after_servo) << ","
                        << ms(t_after_servo, t_after_visualize) << ","
                        << ms(t_read_start, t_after_visualize) << ","
                        << reacquire_frames_this_row << ","
                        << csv_bbox.x << "," << csv_bbox.y << ","
                        << csv_bbox.width << "," << csv_bbox.height << ","
                        << track_kcf_scale << "," << track_kcf_patch_w << "," << track_kcf_patch_h << ","
                        << csv_kcf_bbox.x << "," << csv_kcf_bbox.y << "," << conf << ","
                        << exec_state << "," << read_interval_ms << ","
                        << t_ms << "," << control_command.setpointX() << "," << control_command.setpointY() << ","
                        << estimated_pos.x << "," << estimated_pos.y << ","
                        << servo_cmd.pan_cmd << "," << servo_cmd.tilt_cmd << ","
                        << control_command.kpX() << ","
                        << cap.pan_cmd << "," << cap.tilt_cmd << "," << (los_mode ? "los" : "legacy") << ","
                        << csv_raw_ncc << "," << csv_cand_box.x << "," << csv_cand_box.y << ","
                        << csv_cand_box.width << "," << csv_cand_box.height << ","
                        << los_pan << "," << los_tilt << "," << los_rate_pan << "," << los_rate_tilt << "\n";
        }

        // [진단용] 이번 프레임의 "카메라 대기"를 제외한 나머지(전처리~표시~waitKey) 소요 시간 누적
        accum_process_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_after_read).count();
    }

    // [안전 종료] 신호로 빠져나온 경우 종료 사유를 신호로 기록 (신호 때문에 read가 실패한 경우도 포함)
    if (g_stop_signal) {
        exit_reason = (g_stop_signal == SIGINT) ? "SIGINT" : "SIGTERM";
        std::cout << "[System] 종료 신호(" << exit_reason << ") 수신 - 정상 종료 경로로 정리합니다 "
                  << "(서보 중립 복귀, CSV 저장)" << std::endl;
    }

    {
        double elapsed_sec  = (last_timestamp_ms - session_start_ms) / 1000.0;   // 영상 기준
        double wall_sec     = std::chrono::duration<double>(std::chrono::steady_clock::now() - session_start_wall).count();
        int    total_frames = current_frame.frame_count;
        double avg_fps      = (wall_sec > 0.0)   ? (total_frames / wall_sec) : 0.0;
        double track_rate   = (total_frames > 0) ? (100.0 * stat_track_frames / total_frames) : 0.0;

        std::cout << "\n===== 세션 요약 =====" << std::endl;
        std::cout << "총 프레임     : " << total_frames << "프레임" << std::endl;
        std::cout << "영상 경과 시간: " << std::fixed << std::setprecision(1) << elapsed_sec << "s" << std::endl;
        std::cout << "실행 시간     : " << wall_sec << "s" << std::endl;
        std::cout << "평균 처리 FPS : " << avg_fps << std::endl;
        std::cout << "추적 성공률   : " << track_rate << "%" << std::endl;
        std::cout << "LOST 발생     : " << stat_lost_count << "회" << std::endl;
        std::cout << "재획득 성공   : " << stat_reacquire_success << "회" << std::endl;
        std::cout << "재획득 실패   : " << stat_reacquire_fail    << "회" << std::endl;
        std::cout << "종료 사유     : " << exit_reason << std::endl;
        if (!useFile) {
            // (코드 리뷰 4번) 라이브 드롭률 추정 — 전제·한계는 common/FrameDropStats.hpp 참고
            FrameDropEstimate drop = estimateFrameDrops(drop_ref_read_ms, prev_read_time_ms,
                                                        frames_read, VideoInput::kLiveFps);
            std::cout << "드롭 추정     : " << drop.dropped << " / " << drop.expected << "프레임 ("
                      << std::setprecision(2) << 100.0 * drop.drop_rate << "%, 읽음 " << drop.read
                      << ", 기준 " << VideoInput::kLiveFps << "fps)" << std::endl;
        }
        std::cout << "=====================" << std::endl;
    }
    std::cout << "[System] 루프 종료" << std::endl;
    video_input.release();
    if (showGui) {
        cv::destroyAllWindows();
    }
    // 신호로 중단된 실행은 셸 관례(128 + 신호 번호, SIGINT=130)로 반환해 스크립트가 정상 완료와 구분하게 한다.
    // 소멸자(서보 중립 복귀·CSV flush)는 return 이후 그대로 실행된다.
    return g_stop_signal ? 128 + g_stop_signal : 0;
}
