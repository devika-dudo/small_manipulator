#ifndef ARDUINO_COMMS_HPP
#define ARDUINO_COMMS_HPP
#include <libserial/SerialPort.h>
#include <string>
#include <vector>
#include <sstream>
#include <iostream>
#include <chrono>
#include <thread>
#include <algorithm>
#include <cctype>

inline LibSerial::BaudRate convert_baud_rate(int baud_rate) {
    switch (baud_rate) {
        case 9600: return LibSerial::BaudRate::BAUD_9600;
        case 19200: return LibSerial::BaudRate::BAUD_19200;
        case 38400: return LibSerial::BaudRate::BAUD_38400;
        case 57600: return LibSerial::BaudRate::BAUD_57600;
        case 115200: return LibSerial::BaudRate::BAUD_115200;
        default:
            std::cerr << "[Warning] Unsupported baud rate " << baud_rate << ", using 115200.\n";
            return LibSerial::BaudRate::BAUD_115200;
    }
}

class ArduinoComms {
public:
    ArduinoComms() = default;
    
    void connect(const std::string& port, int baud, int timeout_ms = 10000) {
        timeout_ms_ = timeout_ms;
        
        try {
            serial_conn_.Open(port);
            serial_conn_.SetBaudRate(convert_baud_rate(baud));
            
            // Wait for Arduino bootloader and setup to complete
            std::this_thread::sleep_for(std::chrono::milliseconds(2000));
            
            std::cout << "[Info] Connected to Arduino on " << port << " at " << baud << " baud\n";
            
            // Clear any initial data in the buffer
            serial_conn_.FlushIOBuffers();
            
            // Send RESET command to ensure clean state
            send_command("RESET\r");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            
            // Test communication and encoder values format
            std::vector<int> test_encoders;
            read_encoder_values(test_encoders);
            std::cout << "[Info] Initial encoder values: ";
            for (size_t i = 0; i < test_encoders.size(); i++) {
                std::cout << test_encoders[i] << " ";
            }
            std::cout << std::endl;
            
        } catch (const LibSerial::OpenFailed&) {
            std::cerr << "[Error] Failed to open serial port " << port << "\n";
        } catch (const std::exception& e) {
            std::cerr << "[Error] Exception during connect: " << e.what() << "\n";
        }
    }
    
    void disconnect() {
        if (is_connected()) {
            serial_conn_.Close();
        }
    }
    
    bool is_connected() const {
        return serial_conn_.IsOpen();
    }
    
    void set_motor_values(const std::vector<int>& motor_values) {
        if (motor_values.size() != 6) {
            std::cerr << "[Error] Expected 6 motor values, got " << motor_values.size() << ".\n";
            return;
        }
        
        std::stringstream ss;
        ss << "MOVEALL";
        for (int val : motor_values) {
            ss << " " << val;
        }
        ss << "\n";
        
        send_command(ss.str());
    }
    
    void read_encoder_values(std::vector<int>& joint_encoders) {
        joint_encoders.clear();
        
        // Add small delay to prevent overwhelming Arduino
        static auto last_read_time = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_read_time);
        
        if (time_since_last.count() < 20) { // Minimum 20ms between reads
            std::this_thread::sleep_for(std::chrono::milliseconds(20 - time_since_last.count()));
        }
        last_read_time = std::chrono::steady_clock::now();
        
        // Try multiple attempts if needed
        for (int attempt = 0; attempt < 3; attempt++) {
            std::string response = send_command("ENC\n");
            
            // Debug output to see what we're actually getting
            std::cout << "[Debug] Raw encoder response: '" << response << "'" << std::endl;
            
            if (response.empty()) {
                std::cerr << "[Warning] Empty response on attempt " << (attempt+1) 
                          << "/3, retrying..." << std::endl;
                std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Longer delay between retries
                continue;
            }
            
            std::stringstream ss(response);
            int val;
            while (ss >> val) {
                joint_encoders.push_back(val);
            }
            
            // Success - we got exactly 6 values
            if (joint_encoders.size() == 6) {
                return;
            }
            
            // Try to fix the issue
            if (joint_encoders.size() > 6) {
                std::cerr << "[Fix] Got " << joint_encoders.size() 
                          << " values, truncating to first 6" << std::endl;
                joint_encoders.resize(6);
                return;
            } else if (joint_encoders.size() > 0) {
                std::cerr << "[Error] Only got " << joint_encoders.size() 
                          << " values, filling remainder with zeros" << std::endl;
                // Fill with 0 if not enough data
                while (joint_encoders.size() < 6) {
                    joint_encoders.push_back(0);
                }
                return;
            }
            
            // If we get here, we got 0 values - retry
            std::cerr << "[Warning] Got 0 encoder values, attempt " << (attempt+1) 
                      << "/3, retrying..." << std::endl;
            joint_encoders.clear();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        
        // If all attempts failed, fill with zeros
        std::cerr << "[Error] Failed to get encoder values after 3 attempts, using zeros" << std::endl;
        joint_encoders = std::vector<int>(6, 0);
    }
    
private:
    LibSerial::SerialPort serial_conn_;
    int timeout_ms_{0};
    
    std::string send_command(const std::string& cmd) {
    if (!is_connected()) {
        std::cerr << "[Error] Cannot send command - not connected to Arduino.\n";
        return "";
    }

    try {
        // Clear buffers and send command
        serial_conn_.FlushIOBuffers();
        serial_conn_.Write(cmd);

        // Use a simpler approach - just try to read with timeout
        std::string response;
        
        try {
            // Try to read directly with a reasonable timeout
            serial_conn_.ReadLine(response, '\n', timeout_ms_); // Use class timeout
            
            // Debug: Show what we actually received
            std::cout << "[Debug] Raw response (length=" << response.length() 
                      << "): '" << response << "'" << std::endl;
            
            // Clean up trailing whitespace only
            while (!response.empty() && (response.back() == '\n' || response.back() == '\r')) {
                response.pop_back();
            }
            
            // Debug: Show after cleaning  
            std::cout << "[Debug] Cleaned response (length=" << response.length() 
                      << "): '" << response << "'" << std::endl;

            // Return response (even if empty - let caller handle)
            if (!response.empty()) {
                std::cout << "[Debug] Successfully read response: '" << response << "'" << std::endl;
            } else {
                std::cout << "[Debug] Got empty response" << std::endl;
            }
            return response;
            
        } catch (const LibSerial::ReadTimeout&) {
            std::cerr << "[Timeout] No response from Arduino after " << timeout_ms_ << "ms.\n";
            return "";
        } catch (const std::exception& read_ex) {
            std::cerr << "[Error] ReadLine exception: " << read_ex.what() << std::endl;
            return "";
        }
        
    } catch (const std::exception& e) {
        std::cerr << "[Error] Exception during serial communication: " << e.what() << "\n";
        return "";
    }
}
};

#endif // ARDUINO_COMMS_HPP
