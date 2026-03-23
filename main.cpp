#include <iostream>
#include <vector>
#include <cstdint>
#include <thread>
#include <atomic>
#include <iomanip>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <cstring>
#include <cerrno>
#include <chrono>
#include <ctime>
#include <mutex>
#include <string>

// ─────────────────────────────────────────────────────────────────────────────
// Константы CRSF-фрейма кастомной телеметрии
//
// Структура payload (6 байт, порядок big-endian):
//   payload[0..1] — frequency, uint16_t, МГц (100–6000)
//   payload[2..3] — power,     uint16_t, мВт
//   payload[4..5] — angle,     uint16_t, градусы (0–360)
// ─────────────────────────────────────────────────────────────────────────────
static constexpr uint8_t  CRSF_SYNC_BYTE        = 0x10;
static constexpr uint8_t  CRSF_FRAMETYPE_CUSTOM  = 0x52;
static constexpr uint8_t  CUSTOM_PAYLOAD_LEN     = 6;
// Полный размер фрейма: sync(1) + len(1) + type(1) + payload(6) + crc(1) = 10
static constexpr uint8_t  CUSTOM_FRAME_LEN       = CUSTOM_PAYLOAD_LEN + 4;

// ─────────────────────────────────────────────────────────────────────────────
// CRC-8 (poly 0xD5) — тот же алгоритм, что в calculateCRSFCRC на стороне
// передатчика.  Считается по диапазону [type .. payload], без sync и len.
// ─────────────────────────────────────────────────────────────────────────────
static uint8_t crsfCRC8(const uint8_t* data, size_t len, uint8_t crc = 0)
{
    static constexpr uint8_t POLY = 0xD5;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x80) ? ((crc << 1) ^ POLY) : (crc << 1);
    }
    return crc;
}

// ─────────────────────────────────────────────────────────────────────────────
// Попытка распарсить кастомный телеметрический фрейм из буфера.
//
// Структура фрейма (10 байт):
//   [0]  0xC8  — sync
//   [1]  0x08  — len = payload(6) + type(1) + crc(1) = 8
//   [2]  0x52  — type CRSF_FRAMETYPE_CUSTOM_DATA
//   [3]  freq_hi  — (frequency >> 8) & 0xFF   // uint16_t, МГц
//   [4]  freq_lo  —  frequency       & 0xFF
//   [5]  pwr_hi   — (power >> 8)     & 0xFF   // uint16_t, мВт
//   [6]  pwr_lo   —  power           & 0xFF
//   [7]  ang_hi   — (angle >> 8)     & 0xFF   // uint16_t, градусы 0–360
//   [8]  ang_lo   —  angle           & 0xFF
//   [9]  crc      — CRC-8/D5 от байт [2..8]
//
// Возвращает true, если нашли валидный фрейм внутри data[0..len).
// ─────────────────────────────────────────────────────────────────────────────
static bool tryDecodeCustomTelemetry(const uint8_t* data, size_t len)
{
    // Ищем sync-байт в буфере (на случай, если пришло несколько байт)
    for (size_t offset = 0; offset + CUSTOM_FRAME_LEN <= len; ++offset) {
        if (data[offset]     != CRSF_SYNC_BYTE)         continue;
        if (data[offset + 1] != CUSTOM_PAYLOAD_LEN + 2)  continue; // len-поле = 8
        if (data[offset + 2] != CRSF_FRAMETYPE_CUSTOM)   continue;

        const uint8_t* frame = data + offset;

        // Проверяем CRC: считаем от type (frame[2]) по payload (frame[3..8])
        uint8_t calcCrc = crsfCRC8(&frame[2], 1 + CUSTOM_PAYLOAD_LEN);
        uint8_t recvCrc = frame[CUSTOM_FRAME_LEN - 1];

        if (calcCrc != recvCrc) {
            std::cout << "  \033[91m[DECODE] CRC mismatch: calc=0x"
                      << std::hex << std::uppercase
                      << std::setw(2) << std::setfill('0') << (int)calcCrc
                      << " recv=0x"
                      << std::setw(2) << std::setfill('0') << (int)recvCrc
                      << "\033[0m\n";
            continue;
        }

        // Распаковываем поля из payload (big-endian)
        const uint8_t* p = &frame[3]; // начало payload
        uint16_t frequency = ((uint16_t)p[0] << 8) | p[1]; // МГц, 100–6000
        uint16_t power     = ((uint16_t)p[2] << 8) | p[3]; // мВт
        uint16_t angle     = ((uint16_t)p[4] << 8) | p[5]; // градусы, 0–360

        std::cout << "  \033[96m[DECODE]\033[0m"
                  << " freq="   << std::dec << frequency << " MHz"
                  << "  power=" << power                 << " mW"
                  << "  angle=" << angle                 << " deg"
                  << "  crc=OK\n";

        return true;
    }
    return false;
}

// ─────────────────────────────────────────────────────────────────────────────

class CRSFReceiver {
private:
    int fd = -1;
    std::atomic<bool> running{false};
    std::thread readThread;

    bool decodeMode = false; // флаг --decode

    // Хранение предыдущего пакета для сравнения
    std::vector<uint8_t> previousPacket;
    std::mutex packetMutex;

    // Счётчик одинаковых пакетов (для информативности)
    int unchangedCount = 0;
    static constexpr int SHOW_UNCHANGED_INTERVAL = 100;

public:
    explicit CRSFReceiver(bool decode) : decodeMode(decode) {}
    ~CRSFReceiver() { stop(); }

    bool initialize(const std::string& port, int baud = 460800) {
        fd = open(port.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            std::cerr << "Cannot open " << port << ": " << strerror(errno) << std::endl;
            return false;
        }

        struct termios tty{};
        if (tcgetattr(fd, &tty) != 0) {
            std::cerr << "tcgetattr failed: " << strerror(errno) << std::endl;
            return false;
        }

        speed_t speed = B460800;
        cfsetispeed(&tty, speed);
        cfsetospeed(&tty, speed);

        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_cflag |= CLOCAL | CREAD;
        tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
        tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        tty.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK | ISTRIP | ICRNL | IGNCR);
        tty.c_oflag &= ~OPOST;
        tty.c_cc[VTIME] = 1;
        tty.c_cc[VMIN]  = 0;

        if (tcsetattr(fd, TCSANOW, &tty) != 0) {
            std::cerr << "tcsetattr failed: " << strerror(errno) << std::endl;
            return false;
        }

        tcflush(fd, TCIOFLUSH);

        std::cout << "Port " << port << " opened at " << baud << " baud" << std::endl;
        return true;
    }

    void start() {
        running = true;
        readThread = std::thread(&CRSFReceiver::readLoop, this);
    }

    void stop() {
        running = false;
        if (readThread.joinable()) readThread.join();
        if (fd >= 0) { close(fd); fd = -1; }
    }

private:
    bool packetsDiffer(const std::vector<uint8_t>& current,
                       const std::vector<uint8_t>& previous)
    {
        if (current.size() != previous.size()) return true;
        for (size_t i = 0; i < current.size(); ++i)
            if (current[i] != previous[i]) return true;
        return false;
    }

    void processData(const uint8_t* data, size_t len) {
        if (len == 0) return;

        std::vector<uint8_t> currentPacket(data, data + len);
        bool hasChanged = false;
        bool showStatus = false;

        {
            std::lock_guard<std::mutex> lock(packetMutex);
            if (previousPacket.empty() || packetsDiffer(currentPacket, previousPacket)) {
                hasChanged = true;
                previousPacket = currentPacket;
                unchangedCount = 0;
            } else {
                ++unchangedCount;
                if (unchangedCount % SHOW_UNCHANGED_INTERVAL == 0)
                    showStatus = true;
            }
        }

        if (hasChanged) {
            printPacket(data, len, /*isChanged=*/true);

            // ── Декодирование кастомного телеметрического фрейма ──────────────
            if (decodeMode) {
                tryDecodeCustomTelemetry(data, len);
            }
        }
    }

    void printPacket(const uint8_t* data, size_t len, bool isChanged) {
        auto now = std::chrono::system_clock::now();
        auto ms  = std::chrono::duration_cast<std::chrono::milliseconds>(
                      now.time_since_epoch()) % 1000;
        auto t   = std::chrono::system_clock::to_time_t(now);
        char tbuf[16];
        std::strftime(tbuf, sizeof(tbuf), "%H:%M:%S", std::localtime(&t));

        std::cout << "[" << tbuf << "."
                  << std::setw(3) << std::setfill('0') << ms.count() << "] "
                  << std::dec << len << "B | ";

        if (isChanged)
            std::cout << "\033[92mHEX:\033[0m ";

        for (size_t i = 0; i < len; ++i)
            std::cout << std::hex << std::uppercase
                      << std::setw(2) << std::setfill('0')
                      << (int)data[i] << " ";

        std::cout << "\n" << std::flush;
    }

    void readLoop() {
        std::vector<uint8_t> buf(256);
        while (running) {
            ssize_t n = read(fd, buf.data(), buf.size());
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                std::cerr << "Read error: " << strerror(errno) << std::endl;
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            if (n > 0)
                processData(buf.data(), static_cast<size_t>(n));
        }
    }
};

// ─────────────────────────────────────────────────────────────────────────────
// Автоматический поиск последовательного порта.
//
// Перебирает кандидатов в порядке приоритета:
//   /dev/ttyACM0, /dev/ttyACM1, /dev/ttyUSB0, /dev/ttyUSB1
//
// Порт считается доступным, если его можно открыть на чтение.
// Возвращает первый найденный порт или пустую строку, если ни один не доступен.
// ─────────────────────────────────────────────────────────────────────────────
static std::string autoDetectPort()
{
    static const std::vector<std::string> CANDIDATES = {
        "/dev/ttyACM0",
        "/dev/ttyACM1",
        "/dev/ttyUSB0",
        "/dev/ttyUSB1",
    };

    std::cout << "Auto-detecting serial port...\n";

    for (const auto& candidate : CANDIDATES) {
        int testFd = open(candidate.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
        if (testFd >= 0) {
            close(testFd);
            std::cout << "  \033[92m[FOUND]\033[0m " << candidate << "\n";
            return candidate;
        }
        std::cout << "  \033[90m[SKIP] \033[0m " << candidate
                  << "  (" << strerror(errno) << ")\n";
    }

    return {};
}

// ─────────────────────────────────────────────────────────────────────────────

static void printUsage(const char* prog) {
    std::cout << "Usage: " << prog << " [--decode] [--port <dev>] [--baud <rate>]\n"
              << "\n"
              << "  --decode       Decode CRSF custom telemetry frames (type 0x52)\n"
              << "                 and print frequency / power / angle fields.\n"
              << "  --port <dev>   Use specific port; skips auto-detection.\n"
              << "                 Auto candidates: ttyACM0, ttyACM1, ttyUSB0, ttyUSB1\n"
              << "  --baud <rate>  Baud rate (default: 460800)\n";
}

int main(int argc, char* argv[]) {
    bool        decodeFlag   = true;
    std::string portOverride;   // пусто → авто-детект
    int         baud         = 460800;

    // ── Разбор аргументов командной строки ────────────────────────────────────
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--decode") {
            decodeFlag = true;
        } else if (arg == "--port" && i + 1 < argc) {
            portOverride = argv[++i];
        } else if (arg == "--baud" && i + 1 < argc) {
            baud = std::stoi(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    std::cout << "CRSF Receiver - raw bytes dump (changed packets only)\n"
              << "======================================================\n";
    if (decodeFlag)
        std::cout << "Decode mode  : ON  (CRSF custom telemetry 0x52 will be parsed)\n";

    // ── Определяем порт ───────────────────────────────────────────────────────
    std::string port;
    if (!portOverride.empty()) {
        port = portOverride;
        std::cout << "Port (manual): " << port << "\n";
    } else {
        port = autoDetectPort();
        if (port.empty()) {
            std::cerr << "\033[91mError:\033[0m no serial port found.\n"
                      << "Checked: ttyACM0, ttyACM1, ttyUSB0, ttyUSB1\n"
                      << "Connect the device or use --port <dev> to specify manually.\n";
            return 1;
        }
    }

    CRSFReceiver receiver(decodeFlag);

    if (!receiver.initialize(port, baud)) {
        std::cerr << "Failed to initialize receiver on " << port << std::endl;
        return 1;
    }

    std::cout << "Press Enter to exit...\n";
    receiver.start();
    std::cin.get();
    receiver.stop();

    std::cout << "Stopped.\n";
    return 0;
}
