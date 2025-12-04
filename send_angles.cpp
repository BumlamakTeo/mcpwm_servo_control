/*
 * USB Serial Angle Sender for ESP32 Servo Control
 * 
 * This program sends angle values to ESP32 via USB Serial JTAG.
 * Compile with: g++ send_angles.cpp -o send_angles
 * 
 * Usage examples:
 *   send_angles COM3           - Sweep pattern at 50Hz
 *   send_angles COM3 sine 100  - Sine wave at 100Hz
 *   send_angles COM3 step 20   - Step pattern at 20Hz
 */

#include <iostream>
#include <string>
#include <cmath>
#include <chrono>
#include <thread>
#include <windows.h>

#define M_PI 3.14159265358979323846

class SerialPort {
private:
    HANDLE hSerial;
    bool connected;

public:
    SerialPort(const char* portName) {
        connected = false;
        
        // Open serial port
        hSerial = CreateFileA(portName,
                             GENERIC_READ | GENERIC_WRITE,
                             0,
                             NULL,
                             OPEN_EXISTING,
                             FILE_ATTRIBUTE_NORMAL,
                             NULL);

        if (hSerial == INVALID_HANDLE_VALUE) {
            if (GetLastError() == ERROR_FILE_NOT_FOUND) {
                std::cerr << "Error: Port " << portName << " not found" << std::endl;
            } else {
                std::cerr << "Error: Could not open port " << portName << std::endl;
            }
            return;
        }

        // Configure serial port
        DCB dcbSerialParams = {0};
        dcbSerialParams.DCBlength = sizeof(dcbSerialParams);

        if (!GetCommState(hSerial, &dcbSerialParams)) {
            std::cerr << "Error: Could not get serial port state" << std::endl;
            return;
        }

        dcbSerialParams.BaudRate = CBR_115200;
        dcbSerialParams.ByteSize = 8;
        dcbSerialParams.StopBits = ONESTOPBIT;
        dcbSerialParams.Parity = NOPARITY;
        dcbSerialParams.fDtrControl = DTR_CONTROL_ENABLE;

        if (!SetCommState(hSerial, &dcbSerialParams)) {
            std::cerr << "Error: Could not set serial port parameters" << std::endl;
            return;
        }

        // Set timeouts
        COMMTIMEOUTS timeouts = {0};
        timeouts.ReadIntervalTimeout = 50;
        timeouts.ReadTotalTimeoutConstant = 50;
        timeouts.ReadTotalTimeoutMultiplier = 10;
        timeouts.WriteTotalTimeoutConstant = 50;
        timeouts.WriteTotalTimeoutMultiplier = 10;

        if (!SetCommTimeouts(hSerial, &timeouts)) {
            std::cerr << "Error: Could not set serial port timeouts" << std::endl;
            return;
        }

        connected = true;
        std::cout << "Connected to " << portName << std::endl;
        
        // Small delay for ESP32 to initialize
        Sleep(100);
    }

    ~SerialPort() {
        if (connected) {
            CloseHandle(hSerial);
        }
    }

    bool isConnected() {
        return connected;
    }

    bool sendAngles(float rotation, float elevation) {
        if (!connected) return false;

        char buffer[64];
        int len = snprintf(buffer, sizeof(buffer), "%.2f,%.2f\n", rotation, elevation);
        
        DWORD bytesWritten;
        if (!WriteFile(hSerial, buffer, len, &bytesWritten, NULL)) {
            std::cerr << "Error writing to serial port" << std::endl;
            return false;
        }

        return bytesWritten == len;
    }

    std::string readResponse(int timeoutMs = 100) {
        if (!connected) return "";

        char buffer[256];
        DWORD bytesRead;
        std::string response;
        
        auto startTime = std::chrono::high_resolution_clock::now();
        
        while (true) {
            auto now = std::chrono::high_resolution_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime).count();
            
            if (elapsed > timeoutMs) {
                break;
            }
            
            if (ReadFile(hSerial, buffer, sizeof(buffer) - 1, &bytesRead, NULL)) {
                if (bytesRead > 0) {
                    buffer[bytesRead] = '\0';
                    response += buffer;
                    
                    // Check if we got a complete line
                    if (response.find('\n') != std::string::npos) {
                        break;
                    }
                }
            }
            
            Sleep(1);
        }
        
        return response;
    }

    void clearBuffer() {
        if (!connected) return;
        
        char buffer[256];
        DWORD bytesRead;
        
        // Read and discard any pending data
        while (ReadFile(hSerial, buffer, sizeof(buffer), &bytesRead, NULL) && bytesRead > 0) {
            // Continue reading until buffer is empty
        }
    }
};

// Generate sweep pattern: oscillates for rotation (0-180) and elevation (0-90)
void generateSweep(double t, double frequency, float& rotation, float& elevation) {
    rotation = 90.0f + 60.0f * sin(2.0 * M_PI * frequency * t);  // 30 to 150 degrees
    elevation = 30.0f + 30.0f * cos(2.0 * M_PI * frequency * t);  // 15 to 75 degrees
}

// Generate sine wave pattern
void generateSine(double t, double frequency, float& rotation, float& elevation) {
    rotation = 90.0f + 60.0f * sin(2.0 * M_PI * frequency * t);  // 30 to 150 degrees
    elevation = 45.0f + 30.0f * sin(2.0 * M_PI * frequency * t * 0.5);  // 15 to 75 degrees, half speed
}

// Generate step pattern: discrete steps
void generateStep(double t, double frequency, float& rotation, float& elevation) {
    int step = (int)(t * frequency) % 5;
    float rot_angles[] = {30.0f, 60.0f, 90.0f, 120.0f, 150.0f};  // 30 to 150 degrees
    float elev_angles[] = {15.0f, 30.0f, 45.0f, 60.0f, 75.0f};   // 15 to 75 degrees
    rotation = rot_angles[step];
    elevation = elev_angles[step];
}

// Generate random walk pattern
void generateRandomWalk(float& rotation, float& elevation) {
    static bool initialized = false;
    if (!initialized) {
        srand((unsigned int)time(NULL));
        initialized = true;
    }
    
    float delta_rot = ((float)rand() / RAND_MAX - 0.5f) * 10.0f;  // ±5 degrees
    float delta_elev = ((float)rand() / RAND_MAX - 0.5f) * 8.0f;   // ±4 degrees
    
    rotation += delta_rot;
    elevation += delta_elev;
    
    // Clamp to valid range
    if (rotation > 180.0f) rotation = 180.0f;
    if (rotation < 0.0f) rotation = 0.0f;
    if (elevation > 90.0f) elevation = 90.0f;
    if (elevation < 0.0f) elevation = 0.0f;
}

// Generate triangle wave pattern
void generateTriangle(double t, double frequency, float& rotation, float& elevation) {
    double period = 1.0 / frequency;
    double phase = fmod(t, period) / period;
    
    // Rotation triangle wave: 30 to 150 degrees
    if (phase < 0.5) {
        rotation = 30.0f + 240.0f * phase;  // 30 to 150
    } else {
        rotation = 150.0f - 240.0f * (phase - 0.5);  // 150 to 30
    }
    
    // Elevation triangle wave: 15 to 75 degrees (phase shifted)
    double elev_phase = fmod(phase + 0.25, 1.0);
    if (elev_phase < 0.5) {
        elevation = 15.0f + 120.0f * elev_phase;  // 15 to 75
    } else {
        elevation = 75.0f - 120.0f * (elev_phase - 0.5);  // 75 to 15
    }
}

// Generate continuous clockwise rotation pattern
void generateRotate(double t, double frequency, float& rotation, float& elevation) {
    // Continuous rotation 0 to 180, wrapping around smoothly
    double phase = fmod(t * frequency, 1.0);
    rotation = phase * 180.0f;  // 0 to 180 degrees continuously
    elevation = 45.0f;  // Keep elevation constant at center
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <COM_PORT> [pattern] [rate_hz]" << std::endl;
        std::cout << "\nPatterns:" << std::endl;
        std::cout << "  sweep     - Smooth sweep (default)" << std::endl;
        std::cout << "  sine      - Sine wave" << std::endl;
        std::cout << "  step      - Discrete steps" << std::endl;
        std::cout << "  triangle  - Triangle wave" << std::endl;
        std::cout << "  random    - Random walk" << std::endl;
        std::cout << "  rotate    - Continuous CW rotation (no jitter)" << std::endl;
        std::cout << "\nRate: 2-5000 Hz (default: 50 Hz)" << std::endl;
        std::cout << "\nExamples:" << std::endl;
        std::cout << "  " << argv[0] << " COM3" << std::endl;
        std::cout << "  " << argv[0] << " COM3 sine 100" << std::endl;
        std::cout << "  " << argv[0] << " COM3 random 20" << std::endl;
        return 1;
    }

    const char* portName = argv[1];
    std::string pattern = (argc > 2) ? argv[2] : "sweep";
    int rateHz = (argc > 3) ? atoi(argv[3]) : 50;

    // Validate rate
    if (rateHz < 2) rateHz = 2;
    if (rateHz > 5000) rateHz = 5000;

    std::cout << "Pattern: " << pattern << ", Rate: " << rateHz << " Hz" << std::endl;

    SerialPort serial(portName);
    if (!serial.isConnected()) {
        return 1;
    }

    // Clear any initial data in buffer
    serial.clearBuffer();

    auto startTime = std::chrono::high_resolution_clock::now();
    int frameCount = 0;
    int ackCount = 0;
    int errorCount = 0;
    float currentRotation = 90.0f;   // Start at center of rotation range
    float currentElevation = 45.0f;  // Start at center of elevation range
    double sweepFrequency = 0.5; // Sweep frequency - with velocity limiting, can be faster

    std::cout << "Sending angles (Ctrl+C to stop)..." << std::endl;
    std::cout << "Waiting for ESP32 responses..." << std::endl;

    while (true) {
        auto frameStart = std::chrono::high_resolution_clock::now();
        
        // Calculate elapsed time
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
            frameStart - startTime).count() / 1000000.0;

        // Generate angles based on pattern
        float rotation, elevation;
        if (pattern == "sine") {
            generateSine(elapsed, sweepFrequency, rotation, elevation);
        } else if (pattern == "step") {
            generateStep(elapsed, sweepFrequency, rotation, elevation);
        } else if (pattern == "triangle") {
            generateTriangle(elapsed, sweepFrequency, rotation, elevation);
        } else if (pattern == "random") {
            rotation = currentRotation;
            elevation = currentElevation;
            generateRandomWalk(rotation, elevation);
        } else if (pattern == "rotate") {
            generateRotate(elapsed, sweepFrequency, rotation, elevation);
        } else { // default sweep
            generateSweep(elapsed, sweepFrequency, rotation, elevation);
        }

        currentRotation = rotation;
        currentElevation = elevation;

        // Send angles
        if (serial.sendAngles(rotation, elevation)) {
            frameCount++;
            
            // Only read responses at lower rates to avoid jitter
            // At high rates, responses slow down the loop
            if (rateHz <= 100) {
                // Read response from ESP32
                std::string response = serial.readResponse(50);
                
                if (!response.empty()) {
                    // Remove newline for display
                    if (response.back() == '\n') {
                        response.pop_back();
                    }
                    
                    // Parse response
                    if (response.find("ACK:") != std::string::npos) {
                        ackCount++;
                        
                        // Extract actual angles from response (format: "ACK: rotation=XX.XX elevation=YY.YY")
                        size_t rotPos = response.find("rotation=");
                        size_t elevPos = response.find("elevation=");
                        
                        if (rotPos != std::string::npos && elevPos != std::string::npos) {
                            float espRotation = atof(response.c_str() + rotPos + 9);
                            float espElevation = atof(response.c_str() + elevPos + 10);
                            
                            // Print status every 10 frames
                            if (frameCount % 10 == 0) {
                                std::cout << "[Frame " << frameCount << "] Sent: R=" << rotation 
                                         << "° E=" << elevation << "° → ESP32: R=" << espRotation 
                                         << "° E=" << espElevation << "° (ACK)" << std::endl;
                            }
                        }
                    } else if (response.find("ERROR:") != std::string::npos) {
                        errorCount++;
                        std::cerr << "[Frame " << frameCount << "] ERROR from ESP32: " 
                                 << response << std::endl;
                    } else {
                        // Unknown response
                        std::cout << "[Frame " << frameCount << "] ESP32 response: " 
                                 << response << std::endl;
                    }
                } else {
                    // No response (might be due to high data rate)
                    if (frameCount % 50 == 0) {
                        std::cout << "[Frame " << frameCount << "] Sent: R=" << rotation 
                                 << "° E=" << elevation << "° (no response)" << std::endl;
                    }
                }
            } else {
                // High speed mode - just print stats periodically
                if (frameCount % 100 == 0) {
                    std::cout << "[Frame " << frameCount << "] Sent: R=" << rotation 
                             << "° E=" << elevation << "° (high-speed mode)" << std::endl;
                }
            }
            
            // Print statistics every 100 frames
            if (frameCount % 100 == 0) {
                std::cout << "=== Statistics: Sent=" << frameCount 
                         << ", ACK=" << ackCount 
                         << ", Errors=" << errorCount << " ===" << std::endl;
            }
        } else {
            std::cerr << "Failed to send angles" << std::endl;
            break;
        }

        // Calculate sleep time to maintain desired rate
        auto frameEnd = std::chrono::high_resolution_clock::now();
        auto frameDuration = std::chrono::duration_cast<std::chrono::microseconds>(
            frameEnd - frameStart).count();
        
        long long targetDuration = 1000000LL / rateHz; // microseconds
        long long sleepTime = targetDuration - frameDuration;

        if (sleepTime > 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(sleepTime));
        }
    }

    return 0;
}
