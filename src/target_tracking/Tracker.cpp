#include "target_tracking/Tracker.hpp"
#include "common/DebugConfig.hpp"
#include "target_tracking/KcfGeometry.hpp"
#include <iostream>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>

// [진단 EO-37] verifyTarget 입력(ROI·템플릿)과 원값(NCC raw, ORB 매칭 수)을 덤프.
// 환경변수 EO_DIAG_VERIFY=<태그> 일 때만 동작. diag 브랜치 전용, main 병합 금지.
static void dumpVerifyDiag(int frame, const cv::Mat& roi, const cv::Mat& tmpl, const cv::Mat& refDesc,
                           float finalConf, cv::Ptr<cv::ORB>& orb, cv::Ptr<cv::DescriptorMatcher>& matcher) {
    const char* tag = std::getenv("EO_DIAG_VERIFY");
    if (!tag || roi.empty()) return;
    const std::string dir = "logs/diag/";
    std::filesystem::create_directories(dir);
    const std::string pre = dir + tag + "_f" + std::to_string(frame);
    cv::imwrite(pre + "_roi.png", roi);
    if (!tmpl.empty()) cv::imwrite(pre + "_tmpl.png", tmpl);

    // NCC 원값: calculateNCCConfidence와 같은 전처리(템플릿 크기로 리사이즈, 채널 맞춤)
    double nccRaw = -2.0;
    if (!tmpl.empty()) {
        cv::Mat r;
        cv::resize(roi, r, tmpl.size());
        if (r.channels() != tmpl.channels())
            cv::cvtColor(r, r, tmpl.channels() == 1 ? cv::COLOR_BGR2GRAY : cv::COLOR_GRAY2BGR);
        cv::Mat res;
        cv::matchTemplate(r, tmpl, res, cv::TM_CCOEFF_NORMED);
        cv::minMaxLoc(res, nullptr, &nccRaw);
    }
    // ORB: calculateORBConfidence와 같은 기준(Hamming 거리 < 80)
    std::vector<cv::KeyPoint> kp;
    cv::Mat desc;
    orb->detectAndCompute(roi, cv::noArray(), kp, desc);
    int good = 0;
    if (!desc.empty() && !refDesc.empty()) {
        std::vector<cv::DMatch> m;
        matcher->match(refDesc, desc, m);
        for (const auto& x : m) if (x.distance < 80.0) good++;
    }
    const std::string csvPath = dir + tag + "_verify.csv";
    const bool newFile = !std::filesystem::exists(csvPath);
    std::ofstream f(csvPath, std::ios::app);
    if (newFile) f << "frame,roi_w,roi_h,tmpl_w,tmpl_h,ncc_raw,ref_desc,cur_kp,good_match,final_conf\n";
    f << frame << "," << roi.cols << "," << roi.rows << "," << tmpl.cols << "," << tmpl.rows << ","
      << nccRaw << "," << refDesc.rows << "," << kp.size() << "," << good << "," << finalConf << "\n";
}

Tracker::Tracker()
    : m_confidence(0.0f), m_isInitialized(false) {
    // 생성자에서는 객체를 할당하지 않고 init 호출 시 할당하는 것이 메모리 관리에 유리합니다.
    m_orb = cv::ORB::create(150);
    // ORB는 Binary 기술자이므로 Hamming 거리를 사용하는 매칭기를 생성합니다.
    m_matcher = cv::DescriptorMatcher::create(cv::DescriptorMatcher::BRUTEFORCE_HAMMING);
}

Tracker::~Tracker() {}

/**
 * @brief KCF 추적기 초기화
 * @param frame 초기 프레임 이미지
 * @param bbox 초기 표적 영역 (AcquisitionManager에서 전달받은 ROI)
 * @return 초기화 성공 여부
 */
bool Tracker::init(const cv::Mat& frame, const cv::Rect& bbox, const cv::Mat& templateImg, const cv::Mat descriptors) {
    if (frame.empty() || bbox.width <= 0 || bbox.height <= 0) {
        std::cerr << "[Tracker] Invalid Init Data!" << std::endl;
        return false;
    }

    try {
        cv::Rect safeRoi = bbox & cv::Rect(0, 0, frame.cols, frame.rows);
        if (safeRoi.width <= 0 || safeRoi.height <= 0) return false;

        // [EO-33/EO-5] 출력 크기는 원 ROI로 고정하고, 배율·스냅은 startKcf()에서 공통 처리
        m_origSize = safeRoi.size();
        startKcf(frame, safeRoi, safeRoi.width < 60);

        m_isInitialized = true;

        // [싱크 교정]: update 함수와의 동역학 매칭을 위해
        // m_lastBbox에는 업스케일링 여부와 상관없이 무조건 '원본 크기(bbox)'를 저장합니다.
        m_lastBbox = safeRoi;

        m_confidence = 1.0f;
        m_frameCount = 0;
        m_smallSizeStreak = 0;
        m_largeSizeStreak = 0;

        std::cout << "[Tracker] KCF Initialized successfully. (Grayscale Target Ready)" << std::endl;
    } catch (const cv::Exception& e) {
        std::cerr << "[Tracker] Init Exception: " << e.what() << std::endl;
        m_isInitialized = false;
        return false;
    }

    return true;
}

/**
 * @brief 추적기 업데이트
 * @param frame 현재 프레임 이미지
 * @param outBbox 업데이트된 표적 영역
 * @return 추적 성공 여부
 */
Tracker::TrackingResult Tracker::update(const cv::Mat& frame, const cv::Mat& refTemplate, const cv::Mat& refDescriptors) {
    // 1. 결과 데이터 구조체 초기화
    TrackingResult result;
    result.needTemplateUpdate = false;
    result.success = false;
    result.bbox = cv::Rect(0, 0, 0, 0);

    // 2. 초기화 상태 및 프레임 유효성 검사
    if (!m_isInitialized || frame.empty()) {
        return result;
    }

    // [Metrics] track_ms 세부 구간 계측용 로컬 변수. result에 바로 쓰지 않는 이유는,
    // 아래 30프레임 주기 블록에서 "result = reinitTracker(...)"로 result 전체가
    // 통째로 교체되는 경로가 있어서, 그보다 먼저 채운 값을 함수 맨 끝에서 한 번에
    // result로 옮겨야 유실되지 않기 때문.
    bool   metric_is_upscaled = false;
    double metric_resize_ms   = 0.0;
    double metric_kcf_core_ms = 0.0;
    double metric_verify_ms   = 0.0;
    double metric_periodic_ms = 0.0;

    // 3. KCF 입력 프레임 생성 (배율은 init/reinit에서 정해진 m_kcfScale 고정)
    const bool isUpscaledMode = (m_kcfScale > 1.0f);
    metric_is_upscaled = isUpscaledMode;
    const float kcfScaleUsed = m_kcfScale;           // 아래 reinit으로 배율이 바뀌어도 이번 프레임 값 기록
    const cv::Size kcfPatchUsed = m_kcfPatch;

    // [Metrics] 배율 != 1일 때 "ROI가 아니라 프레임 전체"를 리사이즈+색변환하는
    // 비용을 KCF 코어 비용과 분리해서 계측한다.
    auto t_resize_start = std::chrono::steady_clock::now();
    cv::Mat kcfInputFrame = makeKcfFrame(frame);
    metric_resize_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_resize_start).count();

    // 4. KCF 추적 엔진 수행 (핵심 추적). bbox는 출력 전용 인자.
    cv::Rect kcfBox;               // KCF 출력 전용 (입력값은 결과에 영향 없음)
    auto t_kcf_start = std::chrono::steady_clock::now();
    bool success = m_tracker->update(kcfInputFrame, kcfBox);
    metric_kcf_core_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_kcf_start).count();
    result.success = success;

    if (success) {
        // 5. 좌표계 복원: 중심만 /s, 크기는 원 ROI 고정
        cv::Rect outBbox = kcfgeom::toOrigBox(kcfBox, m_kcfScale, m_origSize);
        m_frameCount++;

        result.bbox = outBbox;

        // 6. 추적 신뢰도 평가 및 모델 갱신 로직 (주기적 수행)
        // 검증용 ROI는 KCF 입력(축소될 수 있음)이 아니라 원본 프레임에서 자른다.
        // 축소 ROI에서는 ORB 특징점이 사라져 가짜 LOST가 나기 때문.
        // 배율 > 1(소형 표적)이면 기존과 같은 해상도로 보도록 ROI만 확대한다.
        cv::Rect safeRoi = outBbox & cv::Rect(0, 0, frame.cols, frame.rows);
        const float roiScale = isUpscaledMode ? m_kcfScale : 1.0f;

        if (safeRoi.width > 0 && safeRoi.height > 0) {
            cv::Mat currentROI = frame(safeRoi).clone();
            if (isUpscaledMode) {
                cv::resize(currentROI, currentROI, cv::Size(), roiScale, roiScale, cv::INTER_LINEAR);
            }
            // 기존 동작(3채널 KCF 입력에서 크롭)과 템플릿 채널을 맞춘다
            if (currentROI.channels() == 1) {
                cv::cvtColor(currentROI, currentROI, cv::COLOR_GRAY2BGR);
            }

            // a. 현재 추적 위치의 신뢰도 계산
            if (m_frameCount % 5 == 0) {
                auto t_verify_start = std::chrono::steady_clock::now();
                m_confidence = verifyTarget(currentROI, refTemplate, refDescriptors);
                dumpVerifyDiag(m_diagFrame, currentROI, refTemplate, refDescriptors, m_confidence, m_orb, m_matcher);
                metric_verify_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_verify_start).count();
            }

            // b. 30프레임 주기마다 수행하는 정밀 모델 검증 및 업데이트
            if (m_frameCount % 30 == 0) {
                auto t_periodic_start = std::chrono::steady_clock::now();
                cv::Mat grayROI;

                // 1) 전처리: 템플릿 갱신을 위한 흑백 변환
                if (currentROI.channels() == 3) {
                    cv::cvtColor(currentROI, grayROI, cv::COLOR_BGR2GRAY);
                } else {
                    grayROI = currentROI.clone();
                }

                // 2) 이진화 및 노이즈 제거
                cv::Mat binImg;
                cv::threshold(grayROI, binImg, 70, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
                cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
                cv::morphologyEx(binImg, binImg, cv::MORPH_OPEN, kernel);

                // [디버그] 30프레임 주기 템플릿 갱신 시점에 실제로 보고 있는 크롭과
                // 컨투어 분리용 이진화 결과를 저장. New ORB Keypoints가 0으로 찍히는 원인이
                // (a) currentROI 자체가 이상한지 (b) Otsu 이진화가 물체를 못 잡는지 구분 가능.
                if (DebugConfig::kEnableImageDump) {
                    cv::imwrite(DebugConfig::kDebugImageDir + "tracker_update_currentROI_f" + std::to_string(m_frameCount) + ".png",
                                currentROI);
                    cv::imwrite(DebugConfig::kDebugImageDir + "tracker_update_binary_f" + std::to_string(m_frameCount) + ".png",
                                binImg);
                }

                // 3) 외곽선 기반 표적 실측
                std::vector<std::vector<cv::Point>> contours;
                cv::findContours(binImg, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

                int maxObjectWidth = 0;
                cv::Rect maxContourBox = cv::Rect(0, 0, 0, 0);

                for (const auto& contour : contours) {
                    cv::Rect objectBox = cv::boundingRect(contour);
                    if (objectBox.width > maxObjectWidth && objectBox.width > 10) {
                        maxObjectWidth = objectBox.width;
                        maxContourBox = objectBox;
                    }
                }

                // 4) 표적 크기 기반 모드 스위칭 (Adaptive Mode Management)
                int currentOriginalWidth = static_cast<int>(std::lround(maxObjectWidth / roiScale));
                if (currentOriginalWidth <= 0) currentOriginalWidth = outBbox.width;

                if (m_confidence > 0.6f) {
                    // 표적 커지면 원본 모드로, 작아지면 소형 모드로 전환 (배율은 reinit에서 재계산)
                    // -- 단, 단 한 번의 컨투어 측정(조명/그림자에 따라 크게 흔들릴 수 있음)만으로
                    //    KCF를 통째로 재시작(reinitTracker)하면, 그 순간 박스가 아주 살짝만
                    //    표적에서 벗어나 있어도 트래커가 엉뚱한 위치를 "정답"으로 확신하고
                    //    이후 계속 그쪽을 추적하는 사고로 이어질 수 있다.
                    //    그래서 (1) 같은 판정이 연속 N회 나올 때만, (2) 그 시점의 박스 위치가
                    //    직전 프레임 대비 비정상적으로 튀지 않았을 때만 실제 전환을 수행한다.
                    if (m_smallMode && currentOriginalWidth >= 75) {
                        m_largeSizeStreak++;
                        m_smallSizeStreak = 0;

                        if (m_largeSizeStreak >= REINIT_CONFIRM_STREAK) {
                            if (isReinitPositionSane(outBbox)) {
                                std::cout << "[Tracker] 표적 크기 75px 도달(연속 확인)! 원본 모드로 전환" << std::endl;
                                cv::Rect contourRel = maxContourBox; // currentROI(roiScale배) 기준 -> 1x로 환산
                                if (isUpscaledMode) {
                                    contourRel.x = static_cast<int>(contourRel.x / roiScale);
                                    contourRel.y = static_cast<int>(contourRel.y / roiScale);
                                    contourRel.width = static_cast<int>(contourRel.width / roiScale);
                                    contourRel.height = static_cast<int>(contourRel.height / roiScale);
                                }
                                result = reinitTracker(frame, outBbox, false, contourRel);
                                result.bbox = outBbox;
                                result.success = true;
                            } else {
                                std::cout << "[Tracker] 표적 크기 판정은 통과했지만 위치가 비정상적으로 튀어 재시작 보류" << std::endl;
                            }
                            m_largeSizeStreak = 0;
                        }
                    }
                    else if (!m_smallMode && currentOriginalWidth < 50) {
                        m_smallSizeStreak++;
                        m_largeSizeStreak = 0;

                        if (m_smallSizeStreak >= REINIT_CONFIRM_STREAK) {
                            if (isReinitPositionSane(outBbox)) {
                                std::cout << "[Tracker] 표적 크기 50px 미만(연속 확인)! 소형 모드로 전환" << std::endl;
                                cv::Rect contourRel = maxContourBox; // 비소형 모드(roiScale=1)에서 측정했으므로 이미 1x 기준
                                result = reinitTracker(frame, outBbox, true, contourRel);
                                result.bbox = outBbox;
                                result.success = true;
                            } else {
                                std::cout << "[Tracker] 표적 크기 판정은 통과했지만 위치가 비정상적으로 튀어 재시작 보류" << std::endl;
                            }
                            m_smallSizeStreak = 0;
                        }
                    }
                    else {
                        // 크기 판정이 애매해서 스위칭 조건을 벗어났다면 연속 카운트를 리셋
                        m_smallSizeStreak = 0;
                        m_largeSizeStreak = 0;

                        // 5) 안정적인 추적 중이면 템플릿/특징점 갱신 Trigger
                        std::cout << "[Tracker] 현재 모드 유지 (크기 변화 없음)" << std::endl;

                        // NCC 템플릿은 향후 currentROI(박스 전체)와 구도를 맞춰 비교해야 하므로
                        // 박스 전체를 그대로 사용한다.
                        cv::Mat newTemplate = currentROI.clone();

                        // ORB는 setTargetModel의 최초 등록 방식과 동일하게, 배경이 섞이지 않도록
                        // 컨투어로 도려낸 물체 영역(maxContourBox)에서만 추출한다.
                        // 박스 전체(currentROI)로 뽑으면, 표적이 조금만 움직여도 박스 안에 들어있던
                        // 배경(고정 사물) 특징점이 통째로 바뀌면서 매칭 개수가 급락 -> 오탐 LOST로 이어진다.
                        cv::Mat orbSourceROI = currentROI;
                        if (maxContourBox.width > 10 && maxContourBox.height > 10) {
                            cv::Rect tightRoi = maxContourBox & cv::Rect(0, 0, currentROI.cols, currentROI.rows);
                            if (tightRoi.width > 0 && tightRoi.height > 0) {
                                orbSourceROI = currentROI(tightRoi).clone();
                            }
                        }

                        // ORB 특징점 재추출
                        std::vector<cv::KeyPoint> kp;
                        cv::Mat newDescriptors;
                        m_orb->detectAndCompute(orbSourceROI, cv::noArray(), kp, newDescriptors);

                        // 결과 구조체에 업데이트 정보 할당
                        result.needTemplateUpdate = true;
                        result.newTemplate = newTemplate;
                        result.newKeypoints = kp;
                        result.newDescriptors = newDescriptors;

                        std::cout << "[Tracker] Template Update Triggered. New ORB Keypoints: " << kp.size() << std::endl;

                        // [디버그] ORB 추출에 실제로 들어간 크롭(배경 제외 시도 결과)과 키포인트 시각화 저장.
                        // orbSourceROI가 currentROI 전체인지 tightRoi로 좁혀졌는지, 그리고 그 크롭이
                        // 비어있거나 무늬 없는 영역인지를 여기서 바로 확인할 수 있다.
                        if (DebugConfig::kEnableImageDump) {
                            cv::imwrite(DebugConfig::kDebugImageDir + "tracker_update_orbSource_f" + std::to_string(m_frameCount) + ".png",
                                        orbSourceROI);
                            if (!orbSourceROI.empty()) {
                                cv::Mat kpVis;
                                cv::drawKeypoints(orbSourceROI, kp, kpVis, cv::Scalar(0, 255, 0));
                                cv::imwrite(DebugConfig::kDebugImageDir + "tracker_update_keypoints_f" + std::to_string(m_frameCount) + ".png",
                                            kpVis);
                            }
                        }
                    }
                }

                metric_periodic_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_periodic_start).count();
            }
        } else {
            m_confidence = 0.0f; // ROI 확보 실패 시 신뢰도 0
        }

        m_lastBbox = outBbox; // 최종 추적 성공 위치 업데이트
    } else {
        // 8. 추적 실패 처리
        m_confidence = 0.0f;
        m_isInitialized = false; // 추적기 초기화 상태 해제 (상위 FSM에 재획득 유도)
        std::cout << "[Tracker] Target LOST" << std::endl;
    }

    // [Metrics] 위에서 계산한 세부 구간 값을 최종 result에 반영.
    // reinitTracker()가 위에서 result를 통째로 재할당했더라도, 이 대입은 그 이후에
    // 실행되므로 계측값이 사라지지 않는다.
    result.is_upscaled = metric_is_upscaled;
    result.resize_ms   = metric_resize_ms;
    result.kcf_core_ms = metric_kcf_core_ms;
    result.verify_ms   = metric_verify_ms;
    result.periodic_ms = metric_periodic_ms;
    result.kcf_scale   = kcfScaleUsed;
    result.kcf_patch_w = kcfPatchUsed.width;
    result.kcf_patch_h = kcfPatchUsed.height;

    return result;
}

/**
 * @brief 현재 추적된 표적의 신뢰도를 검증
 * @param currentROI 현재 추적된 표적 영역
 * @return 신뢰도 점수
 */
float Tracker::verifyTarget(const cv::Mat& currentROI, const cv::Mat& refTemplate, const cv::Mat& refDescriptors) {
    if (currentROI.empty()) return 0.0f;

    // [수정] 기존엔 ORB 매칭이 살짝(0.1)만 넘어도 NCC를 보지도 않고 그 값을 그대로 conf로
    // 반환했다. 그런데 KCF가 배경에 눌러앉은 상태에서도 배경 텍스처가 우연히 ORB 매칭을
    // 몇 개 만들어내는 경우가 있어서, conf가 계속 거짓으로 높게 나오는 문제가 있었다.
    // verifyCandidate()(REACQUIRE 검증용)에 이미 있던 "NCC 과락이면 ORB와 무관하게 저점"
    // 융합 로직을 TRACK 상태의 conf 계산에도 동일하게 적용한다.
    const int MIN_DESCRIPTOR_COUNT = 7;
    bool hasDescriptors = (refDescriptors.rows >= MIN_DESCRIPTOR_COUNT);
    bool hasTemplate = !refTemplate.empty();

    if (!hasDescriptors && !hasTemplate) {
        return 0.2f; // 비교 기준 자체가 없는 비정상 상황
    }

    // 1. NCC 먼저 정직하게 측정 (원본과의 형태/밝기 유사도)
    float nccScore = hasTemplate ? calculateNCCConfidence(currentROI, refTemplate) : 0.0f;

    // 특징점 기준 자체가 빈약하면(원본이 무늬 없는 표적) NCC만으로 판단
    if (!hasDescriptors) {
        return nccScore;
    }

    // 2. [핵심] NCC가 과락이면 ORB 매칭 개수가 아무리 많아도 배경의 우연한 매칭일
    //    가능성이 높으므로 무조건 저점 처리한다.
    if (hasTemplate && nccScore <= 0.20f) {
        return 0.0f;
    }

    float orbScore = calculateORBConfidence(currentROI, refDescriptors);

    if (!hasTemplate) {
        // 원본 템플릿이 없으면 ORB 단독 판단 (기존 동작 유지)
        return orbScore;
    }

    // 3. NCC와 ORB 융합: ORB가 충분히 강하면 두 점수를 섞고, 약하면 NCC 위주로 반영
    if (orbScore >= 0.40f) {
        return (orbScore * 0.4f) + (nccScore * 0.6f);
    } else {
        return nccScore * 0.7f;
    }
}

/**
 * @brief ORB 매칭을 통한 신뢰도 계산
 * @param currentROI 현재 추적된 표적 영역
 * @return ORB 매칭 기반 신뢰도 점수 (0.0 ~ 1.0)
 * - 매칭된 특징점 수를 기반으로 간단히 계산하며, 15개 이상의 매칭은 1.0으로 간주
 * - 매칭 거리가 80 이하인 경우를 좋은 매칭으로 간주 (경험적 기준)
 */
float Tracker::calculateORBConfidence(const cv::Mat& currentROI, const cv::Mat& refDescriptors) {
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;
    m_orb->detectAndCompute(currentROI, cv::noArray(), keypoints, descriptors);

    if (descriptors.empty()) return 0.0f;

    std::vector<cv::DMatch> matches;
    m_matcher->match(refDescriptors, descriptors, matches);

    int goodMatchCount = 0;
    for (const auto& match : matches) {
        if (match.distance < 80.0) goodMatchCount++;
    }

    //std::cout << "[Tracker: Debug] ORB Matches: " << goodMatchCount << std::endl;
    return std::min(static_cast<float>(goodMatchCount) / 15.0f, 1.0f);
}

/**
 * @brief NCC 매칭을 통한 신뢰도 계산
 * @param currentROI 현재 추적된 표적 영역
 * @return NCC 매칭 기반 신뢰도 점수 (0.0 ~ 1.0)
 * - NCC 결과는 -1.0 ~ 1.0 범위이므로, 0.0 미만은 0.0으로 보정하여 반환
 */
float Tracker::calculateNCCConfidence(const cv::Mat& currentROI, const cv::Mat& refTemplate) {
    if (refTemplate.empty() || currentROI.empty()) return 0.0f;

    cv::Mat res, resizedROI;
    cv::resize(currentROI, resizedROI, refTemplate.size());

    // NCC 매칭을 위해 입력 이미지와 템플릿의 채널 수가 다르면, 안전하게 맞춰주는 전처리 단계
    if (resizedROI.channels() != refTemplate.channels()) {
        if (refTemplate.channels() == 1 && resizedROI.channels() == 3) {
            // 정답지가 흑백인데 입력이 컬러라면, 입력을 흑백으로 변환
            cv::cvtColor(resizedROI, resizedROI, cv::COLOR_BGR2GRAY);
        }
        else if (refTemplate.channels() == 3 && resizedROI.channels() == 1) {
            // 정답지가 컬러인데 입력이 흑백이라면, 입력을 가짜 컬러로 확장
            cv::cvtColor(resizedROI, resizedROI, cv::COLOR_GRAY2BGR);
        }
    }

    static int cnt = 0;
    cv::matchTemplate(resizedROI, refTemplate, res, cv::TM_CCOEFF_NORMED);

    double minVal, maxVal;
    cv::minMaxLoc(res, &minVal, &maxVal);

    float rawNcc = static_cast<float>(maxVal);

    // ★ [핵심 보정 알고리즘] ★
    // rawNcc가 0.45 이상이면 거의 완벽히 잡은 상태이므로 0.9 ~ 1.0으로 매핑하고,
    // 0.2 이하로 떨어지면 완전히 놓친 배경 상태로 매핑합니다.
    float finalConf = 0.0f;
    float minThresh = 0.25f;
    float maxThresh = 0.48f;

    if (rawNcc >= maxThresh) {
        finalConf = 1.0f;
    } else if (rawNcc <= minThresh) {
        finalConf = 0.0f;
    } else {
        // 중간 구간 선형 보정 (0.25 ~ 0.48 사이의 점수를 0.0 ~ 1.0으로 확대)
        finalConf = (rawNcc - minThresh) / (maxThresh - minThresh);
    }

    // 디버그용 출력으로 실제 원본 점수와 보정 점수를 같이 모니터링합니다.
    // std::cout << "[NCC Debug] Raw: " << rawNcc << " -> Enhanced Conf: " << finalConf << std::endl;

    return finalConf;
}

/**
 * @brief reinitTracker 직전 안전장치
 * outBbox(이번 프레임 KCF 결과)가 m_lastBbox(직전 프레임 위치) 대비 한 프레임 만에
 * 비정상적으로 멀리 이동했다면, KCF가 이미 엉뚱한 곳을 잡았을 가능성이 높다고 보고
 * 그 위치를 "정답"으로 믿고 재시작하는 것을 보류한다.
 */
bool Tracker::isReinitPositionSane(const cv::Rect& newBox) const {
    if (m_lastBbox.width <= 0 || m_lastBbox.height <= 0) return true; // 비교 기준이 없으면 통과

    cv::Point2f prevCenter(m_lastBbox.x + m_lastBbox.width / 2.0f, m_lastBbox.y + m_lastBbox.height / 2.0f);
    cv::Point2f newCenter(newBox.x + newBox.width / 2.0f, newBox.y + newBox.height / 2.0f);

    double dist = cv::norm(newCenter - prevCenter);

    // 한 프레임 만의 이동치고 박스 크기(가로/세로 중 큰 값)의 1배를 넘으면 비정상으로 간주
    double maxAllowed = std::max({static_cast<double>(m_lastBbox.width), static_cast<double>(m_lastBbox.height), 40.0});

    if (dist > maxAllowed) {
        std::cout << "[Tracker] Reinit 위치 이상 감지: 직전 대비 " << dist
                  << "px 이동 (허용치 " << maxAllowed << "px)" << std::endl;
        return false;
    }
    return true;
}

Tracker::TrackingResult Tracker::reinitTracker(const cv::Mat& frame, const cv::Rect& outBbox, bool smallMode,
                                                const cv::Rect& tightObjectRectRel) {
    TrackingResult result;
    result.needTemplateUpdate = true;

    // 1. 공통 안전 영역 도려내기 및 1배 원본 정답지 스냅샷 백업
    cv::Rect origSafeRoi = outBbox & cv::Rect(0, 0, frame.cols, frame.rows);
    result.newTemplate = frame(origSafeRoi).clone();

    // 2. 공통 ORB 기술자 데이터 업데이트
    // setTargetModel/주기 갱신과 동일하게, 배경이 섞이지 않도록 가능하면 컨투어로 도려낸
    // 물체 영역(tightObjectRectRel, origSafeRoi 기준 상대좌표)에서만 ORB를 추출한다.
    cv::Mat orbSourceROI = result.newTemplate;
    if (tightObjectRectRel.width > 10 && tightObjectRectRel.height > 10) {
        cv::Rect tightRoi = tightObjectRectRel & cv::Rect(0, 0, result.newTemplate.cols, result.newTemplate.rows);
        if (tightRoi.width > 0 && tightRoi.height > 0) {
            orbSourceROI = result.newTemplate(tightRoi).clone();
        }
    }

    std::vector<cv::KeyPoint> kp;
    m_orb->detectAndCompute(orbSourceROI, cv::noArray(), kp, result.newDescriptors);
    std::cout << "[Tracker:Reset] New ORB descriptors : " << result.newDescriptors.rows << " points" << std::endl;

    // 3. 기존 KCF 추적기 폐기 후 init()과 같은 배율+스냅 경로로 재시동.
    // 출력 크기(m_origSize)는 유지한다 (outBbox 크기 = m_origSize).
    m_tracker.release();
    startKcf(frame, outBbox, smallMode);
    m_lastBbox = outBbox; // 1배 원본 좌표 박제로 동역학 싱크 수립

    return result;
}

float Tracker::verifyCandidate(const cv::Mat& currentROI, const cv::Mat& refDescriptors, const cv::Mat& refTemplate) {
    if (currentROI.empty()) return 0.0f;

    // 소형 표적 대응을 위한 2배 업스케일링 유지
    cv::Mat verifiedRoi = currentROI.clone();
    if (currentROI.cols < 60) {
        cv::resize(currentROI, verifiedRoi, cv::Size(), 2.0, 2.0, cv::INTER_LINEAR);
    }

    // [Step 1] NCC 점수 먼저 정직하게 측정
    float nccScore = 0.0f;
    if (!refTemplate.empty()) {
        nccScore = calculateNCCConfidence(verifiedRoi, refTemplate);
    }

    // [Step 2] ORB 점수 측정
    float orbScore = calculateORBConfidence(verifiedRoi, refDescriptors);

    float finalScore = 0.0f;

    int baseDescriptorCount = refDescriptors.rows;

    if (baseDescriptorCount < 7) {
        // 특징점 수 너무 적으면 NCC만 최종 점수에 반영
        finalScore = nccScore;

        std::cout << "[Tracker: Verify] ORB 배제 (특징점 " << baseDescriptorCount
                    << "개로 부족) - NCC 점수만 반영. Score: " << finalScore << std::endl;
    } else{
        //특징점 풍부하다면 융합 논리 적용
        if (nccScore <= 0.20f) {
            std::cout << "[Tracker: Verify] NCC 과락. 가림 현상 기각." << std::endl;
            return 0.0f;
        }

        if (orbScore >= 0.40f) {
            finalScore = (orbScore * 0.4f) + (nccScore * 0.6f);
        } else {
            // ORB 점수 낮아도 NCC 점수 70% 인정
            finalScore = nccScore * 0.7f;
        }

        std::cout << "[Tracker: Verify] ORB Score: " << orbScore
                    << ", NCC Score: " << nccScore
                    << " -> Final Confidence: " << finalScore << std::endl;
    }

    return finalScore;
}

cv::Mat Tracker::makeKcfFrame(const cv::Mat& frame) const {
    cv::Mat out;
    if (std::abs(m_kcfScale - 1.0f) < 1e-6f) {
        out = frame;
    } else {
        // 축소는 INTER_AREA(앨리어싱 억제), 확대는 기존과 같은 INTER_LINEAR
        const int interp = (m_kcfScale < 1.0f) ? cv::INTER_AREA : cv::INTER_LINEAR;
        cv::resize(frame, out, cv::Size(), m_kcfScale, m_kcfScale, interp);
    }
    // KCF 내부 고정 채널 충돌 방지 (가짜 3채널). PR #4(그레이스케일) 결정 전까지 기존 동작 유지.
    if (out.channels() == 1) {
        cv::cvtColor(out, out, cv::COLOR_GRAY2BGR);
    } else if (out.data == frame.data) {
        out = frame.clone();
    }
    return out;
}

void Tracker::startKcf(const cv::Mat& frame, const cv::Rect& origBox, bool smallMode) {
    m_smallMode = smallMode;
    m_kcfScale  = kcfgeom::computeScale(origBox.size(), smallMode);

    cv::Mat kcfFrame = makeKcfFrame(frame);
    const cv::Rect kcfBox = kcfgeom::toKcfBox(origBox, m_kcfScale, kcfFrame.size());
    m_kcfPatch = cv::Size(kcfBox.width * 2, kcfBox.height * 2);

    // resize=false: KCF 내부 1회 1/2 축소를 끄고 외부 배율 하나로 단일화 -> FFT 패치 = 2 × kcfBox
    cv::TrackerKCF::Params params;
    params.resize = false;
    // OpenCV resize=true 경로는 output_sigma를 1/2 축소 "전" bbox 크기로 계산해(trackerKCF.cpp 202·206행)
    // 패치 대비 정답 레이블이 2배 넓었다. resize=false로 바꾸며 이 효과가 사라져 강건성이 무너졌으므로
    // 그 실효값(기본 1/16 × 2)을 명시한다. (EO-33 11/08, 배율 1 실험에서 기준선 수준 회복 확인)
    params.output_sigma_factor = 1.0f / 8.0f;
    m_tracker = cv::TrackerKCF::create(params);
    m_tracker->init(kcfFrame, kcfBox);

    std::cout << "[Tracker] KCF start: orig " << origBox.width << "x" << origBox.height
              << " -> scale " << m_kcfScale << ", kcf box " << kcfBox.width << "x" << kcfBox.height
              << " (patch " << m_kcfPatch.width << "x" << m_kcfPatch.height << ")" << std::endl;
}
