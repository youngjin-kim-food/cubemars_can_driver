#include "can_test/motor_can_driver.hpp"
#include <thread>
#include <chrono>
#include <signal.h>
#include <iomanip>

volatile bool running = true;

void signalHandler(int signum) {
    std::cout << "\n종료 신호 감지. 종료합니다...\n";
    running = false;
}

void print_all_motors(CanComms& can_driver) {
    std::cout << "\033[2J\033[H";
    std::cout << "=== 모터 상태 ===\n";
    for (uint8_t i = 1; i <= 6; i++) {
        MotorData d = can_driver.getMotorData(i);
        std::cout << std::fixed << std::setprecision(2);
        std::cout << "M" << (int)i
                  << "  pos=" << std::setw(8) << d.position << "deg"
                  << "  spd=" << std::setw(7) << d.speed << "rpm"
                  << "  cur=" << std::setw(5) << d.current << "A"
                  << "  err=0x" << std::hex << (int)d.error << std::dec
                  << "\n";
    }
}

int main() {
    signal(SIGINT, signalHandler);

    try {
        CanComms can_driver;
        std::cout << "CAN 연결 중...\n";
        can_driver.connect();

        if (!can_driver.connected()) {
            std::cerr << "CAN 연결 실패\n";
            return 1;
        }
        std::cout << "CAN 연결 성공. 모터 응답 대기 중...\n";

        // 모든 모터에 velocity=0 명령을 보내 응답 유도 (CAN 인터페이스 매핑)
        for (int i = 1; i <= 6; i++) {
            can_driver.write_velocity(i, 0.0f);
        }

        // 6개 모터 모두 응답할 때까지 대기 (최대 15초)
        auto wait_start = std::chrono::steady_clock::now();
        while (std::chrono::duration<double>(std::chrono::steady_clock::now() - wait_start).count() < 15.0) {
            int ready = 0;
            for (uint8_t i = 1; i <= 6; i++) {
                MotorData d = can_driver.getMotorData(i);
                if (d.motor_id != 0) ready++;
            }
            std::cout << "\r  응답 모터: " << ready << "/6" << std::flush;
            if (ready >= 6) break;
            // 주기적으로 velocity=0 재전송
            for (int i = 1; i <= 6; i++) can_driver.write_velocity(i, 0.0f);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        std::cout << "\n모터 응답 확인 완료\n";

        // ── STEP 1: Set Origin (임시, 비영구) ──────────────────────────
        std::cout << "\n[STEP 1] 모터 1~6 set_origin 전송 (is_permanent=false)\n";
        for (int i = 1; i <= 6; i++) {
            can_driver.write_set_origin(i, false);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            std::cout << "  Motor " << i << " set_origin 전송 완료\n";
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        // set_origin 후 velocity=0으로 명령 큐 초기화 + 모터 응답 유도
        for (int i = 1; i <= 6; i++) {
            can_driver.write_velocity(i, 0.0f);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        // set_origin 후 위치 확인
        std::cout << "\n[확인] set_origin 후 현재 위치 (전부 0에 가까워야 함):\n";
        for (uint8_t i = 1; i <= 6; i++) {
            MotorData d = can_driver.getMotorData(i);
            std::cout << "  Motor " << (int)i << ": " << std::fixed << std::setprecision(2)
                      << d.position << " deg\n";
        }

        // ── STEP 2: Position-Velocity 테스트 (Enter로 한 단계씩) ────────
        auto wait_enter = [](const std::string& msg) {
            std::cout << "\n▶ " << msg << "  [Enter]\n";
            std::cin.ignore();
        };

        wait_enter("Motor 1: 0° → 30° 이동 시작");
        can_driver.write_position_velocity(1, 30.0f, 2.0f, 5.0f);

        wait_enter("Motor 1: 30° → 0° 복귀");
        can_driver.write_position_velocity(1, 0.0f, 2.0f, 5.0f);

        wait_enter("Motor 2: 0° → 15° 이동 시작");
        can_driver.write_position_velocity(2, 15.0f, 2.0f, 5.0f);

        wait_enter("Motor 2: 15° → 0° 복귀");
        can_driver.write_position_velocity(2, 0.0f, 2.0f, 5.0f);

        wait_enter("Motor 3: 0° → 15° 이동 시작");
        can_driver.write_position_velocity(3, 15.0f, 2.0f, 5.0f);

        wait_enter("Motor 3: 15° → 0° 복귀");
        can_driver.write_position_velocity(3, 0.0f, 2.0f, 5.0f);

        wait_enter("Motor 4: 0° → 15° 이동 시작");
        can_driver.write_position_velocity(4, 15.0f, 2.0f, 5.0f);

        wait_enter("Motor 4: 15° → 0° 복귀");
        can_driver.write_position_velocity(4, 0.0f, 2.0f, 5.0f);

        wait_enter("Motor 5,6: 0° → 15° 이동 시작");
        can_driver.write_position_velocity(5, 15.0f, 2.0f, 5.0f);
        can_driver.write_position_velocity(6, 15.0f, 2.0f, 5.0f);

        wait_enter("Motor 5,6: 15° → 0° 복귀");
        can_driver.write_position_velocity(5, 0.0f, 2.0f, 5.0f);
        can_driver.write_position_velocity(6, 0.0f, 2.0f, 5.0f);

        std::cout << "테스트 완료. 모니터링 시작 (Ctrl+C로 종료)...\n\n";

        // ── 모니터링 루프 ───────────────────────────────────────────────
        while (running) {
            print_all_motors(can_driver);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        std::cout << "종료 중...\n";
        can_driver.disconnect();

    } catch (const std::exception& e) {
        std::cerr << "오류: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
