#include <Arduino.h>
#include <Wire.h>
#include <cmath> // Để sử dụng hàm atan2 và M_PI

// --- Cài đặt MPU6050 ---
const int MPU_ADDR = 0x68;

const int PWR_MGMT_1 = 0x6B;

// Thanh ghi Accelerometer
const int ACCEL_XOUT_H = 0x3B; const int ACCEL_XOUT_L = 0x3C;
const int ACCEL_YOUT_H = 0x3D; const int ACCEL_YOUT_L = 0x3E;
const int ACCEL_ZOUT_H = 0x3F; const int ACCEL_ZOUT_L = 0x40;

// Thanh ghi Gyroscope
const int GYRO_XOUT_H = 0x43; const int GYRO_XOUT_L = 0x44;
const int GYRO_YOUT_H = 0x45; const int GYRO_YOUT_L = 0x46;
const int GYRO_ZOUT_H = 0x47; const int GYRO_ZOUT_L = 0x48;

// --- Cài đặt Joystick và PWM ---
// Bạn cần thay thế bằng giá trị thực tế của bạn
const int deadzoneMin = 90; // Giá trị tối thiểu cho deadzone của joystick (khoảng giữa)
const int deadzoneMax = 165; // Giá trị tối đa cho deadzone của joystick
uint16_t max_speed_percentage = 100; // Tốc độ tối đa 100%

// Chân PWM động cơ (sẽ dùng analogWrite trong hàm loop)
const int leftMotorPWM = 9;
const int rightMotorPWM = 10;

// Các biến PWM đầu ra cuối cùng
int leftPWM = 0;
int rightPWM = 0;

// --- Biến PID ---
double Kp = 10.0;
double Ki = 0.0001;
double Kd = 0.005;


double setpoint = 0.0; // Điểm đặt Yaw mặc định là 0 độ (đi thẳng)
double input = 0.0; // Góc Yaw hiện tại từ MPU6050
double output_pid = 0.0; // Đầu ra từ bộ điều khiển PID
double error, previousError = 0;
double integral = 0;

unsigned long lastTime;

// --- Biến hiệu chỉnh Gyro (bias) ---
double gyroX_bias = 0.0;
double gyroY_bias = 0.0;
double gyroZ_bias = 0.0;

// --- Biến góc từ bộ lọc bổ sung ---
double roll = 0.0;
double pitch = 0.0;
double yaw_gyro_only = 0.0; // Yaw vẫn chỉ từ Gyro, có thể trôi nhẹ

const double alpha = 0.98; // Hệ số bộ lọc bổ sung

uint8_t dummyJoyY = 0;
uint8_t dummyJoyX = 0; // Giá trị mặc định của joystick

#define PID

#ifdef PID
// --- Hàm đọc 1 byte từ thanh ghi của MPU6050 ---
byte readMPU6050(int reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  byte status = Wire.endTransmission(false);
  if (status != 0) { 
    //Serial.print("I2C Write Error (read func): "); Serial.println(status); 
  }
  Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)1, (bool)true);
  if (Wire.available()) {
    return Wire.read();
  } else {
    //Serial.println("I2C Read Error (no data): ");
    return 0; 
  }
}

// --- Hàm ghi 1 byte dữ liệu vào thanh ghi của MPU6050 ---
void writeMPU6050(int reg, int data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  byte status = Wire.endTransmission(true);
  if (status != 0) { 
    //Serial.print("I2C Write Error (write func): "); Serial.println(status); 
  }
}

// --- Hàm đọc dữ liệu Accelerometer ---
void readAccelData(int16_t &accelX, int16_t &accelY, int16_t &accelZ) {
  byte accelX_H = readMPU6050(ACCEL_XOUT_H); byte accelX_L = readMPU6050(ACCEL_XOUT_L);
  byte accelY_H = readMPU6050(ACCEL_YOUT_H); byte accelY_L = readMPU6050(ACCEL_YOUT_L);
  byte accelZ_H = readMPU6050(ACCEL_ZOUT_H); byte accelZ_L = readMPU6050(ACCEL_ZOUT_L);

  accelX = (accelX_H << 8) | accelX_L;
  accelY = (accelY_H << 8) | accelY_L;
  accelZ = (accelZ_H << 8) | accelZ_L;
}

// --- Hàm đọc dữ liệu Gyroscope ---
void readGyroData(int16_t &gyroX, int16_t &gyroY, int16_t &gyroZ) {
  byte gyroX_H = readMPU6050(GYRO_XOUT_H); byte gyroX_L = readMPU6050(GYRO_XOUT_L);
  byte gyroY_H = readMPU6050(GYRO_YOUT_H); byte gyroY_L = readMPU6050(GYRO_YOUT_L);
  byte gyroZ_H = readMPU6050(GYRO_ZOUT_H); byte gyroZ_L = readMPU6050(GYRO_ZOUT_L);

  gyroX = (gyroX_H << 8) | gyroX_L;
  gyroY = (gyroY_H << 8) | gyroY_L;
  gyroZ = (gyroZ_H << 8) | gyroZ_L;
}

// --- Hàm hiệu chỉnh Gyroscope (cả 3 trục) ---
void calibrateGyro() {
  Serial.println("Calibrating Gyroscope... Keep robot still.");
  double sum_gyroX = 0, sum_gyroY = 0, sum_gyroZ = 0;
  int num_readings = 2600; // Đọc nhiều mẫu hơn để chính xác hơn

  for (int i = 0; i < num_readings; i++) {
    int16_t gx, gy, gz;
    readGyroData(gx, gy, gz);
    sum_gyroX += (double)gx / 65.5; // Chuyển đổi sang deg/s
    sum_gyroY += (double)gy / 65.5;
    sum_gyroZ += (double)gz / 65.5;
    delay(1); 
  }
  gyroX_bias = sum_gyroX / num_readings;
  gyroY_bias = sum_gyroY / num_readings;
  gyroZ_bias = sum_gyroZ / num_readings;

  Serial.print("Gyro X Bias: "); Serial.print(gyroX_bias, 4); Serial.println(" deg/s");
  Serial.print("Gyro Y Bias: "); Serial.print(gyroY_bias, 4); Serial.println(" deg/s");
  Serial.print("Gyro Z Bias: "); Serial.print(gyroZ_bias, 4); Serial.println(" deg/s");
  Serial.println("Calibration complete!");
}
#endif

// --- HÀM TÍNH TOÁN PWM ĐÃ ĐƯỢC KẾT HỢP ---
void pwm_calc(uint8_t joyY, uint8_t joyX) {
  static unsigned long lastTurnTime = 0;

  int16_t xOffset = 0, yOffset = 0;
  uint16_t pwmMax = map(max_speed_percentage, 0, 100, 0, 255);
  uint16_t turnMax = map(max_speed_percentage, 0, 100, 0, 255);

  if (joyX < deadzoneMin) {
    xOffset = joyX - deadzoneMin; 
  } else if (joyX > deadzoneMax) {
    xOffset = joyX - deadzoneMax;
  }
  if (joyY < deadzoneMin) {
    yOffset = joyY - deadzoneMin;
  } else if (joyY > deadzoneMax) {
    yOffset = joyY - deadzoneMax;
  }
  bool isJoystickTurning = (abs(xOffset) != 0);
  int16_t speed_joy = map(yOffset, 255 - deadzoneMax, 0 - deadzoneMin, -pwmMax, pwmMax);
  int16_t turn_joy  = -map(xOffset, 255 - deadzoneMax, 0 - deadzoneMin, -turnMax, turnMax); // đảo ngược chiều rẽ
#ifdef PID
  // Đọc dữ liệu MPU6050
  int16_t rawGyroX, rawGyroY, rawGyroZ;
  readGyroData(rawGyroX, rawGyroY, rawGyroZ);
  int16_t rawAccelX, rawAccelY, rawAccelZ;
  readAccelData(rawAccelX, rawAccelY, rawAccelZ);

  double gyroX_dps = ((double)rawGyroX / 65.5) - gyroX_bias;
  double gyroY_dps = ((double)rawGyroY / 65.5) - gyroY_bias;
  double gyroZ_dps = ((double)rawGyroZ / 65.5) - gyroZ_bias;

  unsigned long now = millis();
  double dt = (now - lastTime) / 1000.0;
  lastTime = now;

  double accel_roll = atan2(rawAccelZ, rawAccelY) * 180 / M_PI;
  double accel_pitch = atan2(-rawAccelX, sqrt(rawAccelY*rawAccelY + rawAccelZ*rawAccelZ)) * 180 / M_PI;

  roll += gyroZ_dps * dt;
  pitch += gyroY_dps * dt;

const double GYROZ_NOISE_THRESHOLD = 1.0; // Ngưỡng mạnh hơn để bỏ trôi

if (abs(gyroX_dps) >= GYROZ_NOISE_THRESHOLD) {
    yaw_gyro_only += gyroX_dps * dt;
} else {
    // Nếu dưới ngưỡng, bỏ qua không tích lũy
    // Hoặc tích rất chậm để giữ cảm giác tự nhiên
    yaw_gyro_only += 0.05 * gyroX_dps * dt; // giảm tích lũy 20 lần
}

  // ✨ Bộ lọc bổ sung roll, pitch
  roll = alpha * roll + (1 - alpha) * accel_roll;
  pitch = alpha * pitch + (1 - alpha) * accel_pitch;
  
  input = yaw_gyro_only;
  // ✨ Nếu đang rẽ bằng joystick ⇒ reset bộ đếm thời gian
  if (!isJoystickTurning) {
    lastTurnTime = now;
  }

  // ✨ Tự động cập nhật hướng mới nếu không rẽ trong 3s
  if (isJoystickTurning) {
  setpoint = input;  // cập nhật hướng mới ngay
  integral = 0;
  output_pid = 0;
  lastTurnTime = now;
  }


  // ✨ Không cho PID hoạt động nếu đứng yên
  bool isStandingStill = (abs(yOffset) == 0 && !isJoystickTurning);
  if (isStandingStill) {
    setpoint = input;
    integral = 0;
    output_pid = 0;
  } else {
    error = setpoint - input;
    integral += error * dt;
    double derivative = (error - previousError) / dt;

    output_pid = Kp * error + Ki * integral + Kd * derivative;
    output_pid = constrain(output_pid, -turnMax, turnMax);
    previousError = error;
  }

  int16_t final_turn = isJoystickTurning ? turn_joy : output_pid;
  if (isJoystickTurning) integral = 0;

  leftPWM  = constrain(speed_joy - final_turn, -pwmMax, pwmMax);
  rightPWM = constrain(speed_joy + final_turn, -pwmMax, pwmMax);
    Serial.print("Yaw: "); Serial.print(yaw_gyro_only, 2);
  Serial.print("\tSetpoint: "); Serial.print(setpoint, 2);
  Serial.print("\tturn: "); Serial.print(isJoystickTurning);

#endif
#ifndef PID
  // Nếu không dùng PID, chỉ cần tính toán đơn giản
  leftPWM = constrain(speed_joy - turn_joy, -pwmMax, pwmMax);
  rightPWM = constrain(speed_joy + turn_joy, -pwmMax, pwmMax);
#endif
#ifdef REVERSE_BACK
  if (speed_joy < 0) {
    int16_t temp = leftPWM;
    leftPWM = rightPWM;
    rightPWM = temp;
  }
#endif
  // --- Debug Serial ---
  Serial.print("\tLeft PWM: "); Serial.print(leftPWM);
  Serial.print("\tRight PWM: "); Serial.println(rightPWM);
}


// --- Hàm setup và loop ---
void setup() {
  Serial.begin(115200);
  #ifdef PID
  Wire.begin(); // Khởi tạo giao tiếp I2C

  Serial.println("Initializing MPU6050...");
  writeMPU6050(PWR_MGMT_1, 0x00); // Đánh thức MPU6050
  delay(10); 

  // Kiểm tra sự hiện diện của MPU6050
  Wire.beginTransmission(MPU_ADDR);
  byte status = Wire.endTransmission(true);
  if (status == 0) {
    Serial.println("MPU6050 found successfully!");
  } else {
    Serial.print("MPU6050 not found, I2C error (setup): ");
    Serial.println(status);
    while (true); // Dừng chương trình nếu không tìm thấy MPU6050
  }
  
  calibrateGyro(); // Thực hiện hiệu chỉnh Gyro

  // Đọc dữ liệu ban đầu cho Accel để khởi tạo Roll và Pitch
  int16_t ax, ay, az;
  readAccelData(ax, ay, az);
  roll = atan2(ay, az) * 180 / M_PI;
  pitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180 / M_PI;

  // RẤT QUAN TRỌNG: Khởi tạo lastTime sau khi calibrate và trước loop
  lastTime = millis(); 

  // Khai báo chân PWM (khi bạn thực sự sử dụng analogWrite)
  // Bạn cần cấu hình kênh LEDC cho các chân PWM trên ESP32 nếu muốn dùng độ phân giải 12 bit
  // Ví dụ:
  // ledcSetup(0, 5000, 12); // Kênh 0, tần số 5kHz, 12 bit độ phân giải
  // ledcAttachPin(leftMotorPWM, 0); // Gán chân 9 vào kênh 0
  // ledcSetup(1, 5000, 12); // Kênh 1, tần số 5kHz, 12 bit độ phân giải
  // ledcAttachPin(rightMotorPWM, 1); // Gán chân 10 vào kênh 1

  Serial.println("Robot sẵn sàng! Kết hợp điều khiển Joystick và PID Yaw.");
  #endif
  // pinMode(34, INPUT_PULLUP);
  // pinMode(35, INPUT_PULLUP);
  // pinMode(12, OUTPUT); // Chân 12 cho LED báo hiệu
  // pinMode(14, OUTPUT);
  // pinMode(18, OUTPUT); // Chân 12 cho LED báo hiệu
  // pinMode(19, OUTPUT);
  pinMode(2, OUTPUT);
  digitalWrite(2, HIGH);
  // pinMode(4, OUTPUT);
  delay(100); // Đợi một chút sau setup để đảm bảo mọi thứ ổn định
}

void loop() {
  // digitalWrite(12, HIGH); // Bật LED báo hiệu
  // digitalWrite(14, HIGH);
  // digitalWrite(18, LOW); // Bật LED báo hiệu
  // digitalWrite(19, LOW);
  // if (digitalRead(34) == LOW && digitalRead(35) == LOW) {
  //   dummyJoyY = 128; 
  //   dummyJoyX = 128; 
  // } else {
  //   dummyJoyY = 0; 
  //   dummyJoyX = 128; 
  // }
  // if (digitalRead(35) == HIGH) {
  //   dummyJoyY = 128; 
  //   dummyJoyX = 255; 
  // } 
  

  // pwm_calc(dummyJoyY, dummyJoyX); 
  // analogWrite(2, leftPWM); // Giả sử kênh 0 cho leftMotorPWM
  // analogWrite(4, rightPWM); // Giả sử kênh 1

  delay(10); 
  // // --- Đọc giá trị Joystick ở đây ---
  // // Ví dụ đọc từ thư viện PS2X, thay thế bằng code thực tế của bạn
  // // uint8_t joyY_val = ps2x.AnlY(PS2_STICK_LEFT); 
  // // uint8_t joyX_val = ps2x.AnlX(PS2_STICK_LEFT);

  // // Dùng giá trị giả lập để test nếu chưa có tay cầm PS2
  // uint8_t dummyJoyY = 128; // Tốc độ 0
  // uint8_t dummyJoyX = 128; // Không rẽ

  // // Các ví dụ để thử nghiệm:
  // // Để robot đi thẳng (PID cân bằng): dummyJoyY = 180; dummyJoyX = 128;
  // // Để robot rẽ trái bằng joystick: dummyJoyY = 180; dummyJoyX = 50;
  // // Để robot rẽ phải bằng joystick: dummyJoyY = 180; dummyJoyX = 200;
  // // Để robot đứng yên và xem Yaw ổn định: dummyJoyY = 128; dummyJoyX = 128;

  // pwm_calc(dummyJoyY, dummyJoyX); // Gọi hàm tính toán PWM

  // // --- Điều khiển động cơ thực tế ở đây ---
  // // Sử dụng ledcWrite cho PWM 12 bit trên ESP32
  // // ledcWrite(0, leftPWM); // Giả sử kênh 0 cho leftMotorPWM
  // // ledcWrite(1, rightPWM); // Giả sử kênh 1 cho rightMotorPWM
  
  // // Nếu bạn chỉ dùng analogWrite mặc định 8 bit (0-255), hãy chuyển đổi lại
  // // analogWrite(leftMotorPWM, leftPWM / 16); // Chia 4096 cho 16 để về dải 256
  // // analogWrite(rightMotorPWM, rightPWM / 16);

  // delay(10); // Chu kỳ cập nhật
}