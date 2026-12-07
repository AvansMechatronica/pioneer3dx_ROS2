// =============================================================
// imu_mpu6050.cpp 
// =============================================================
// Author: Gerard Harkema
// Date: November 2025
// Description: MPU6050 IMU interface implementation for ESP32 with micro-ROS
// License: CC BY-NC-SA 4.0
// Note: Comments added for clarity and explanation.

#include "imu_mpu6050.h"

#ifndef TESTING
#include <rmw_microros/time_sync.h>
#endif

// Debug macro configuration - enables serial output for debugging

#ifdef DEBUG_IMU
#define DEBUG_PRINT(fmt, ...) \
    do { \
        Serial.printf("IMU DEBUG: %s:%d:%s(): " fmt, \
                __FILE__, __LINE__, __func__, ##__VA_ARGS__); \
    } while (0)
#else
#define DEBUG_PRINT(fmt, ...) \
    do {} while (0)
#endif

// Constructor: Initializes IMU sensor and sets up ROS publisher
// Parameters:
//   - node: ROS node handle
//   - scl_pin: I2C clock pin
//   - sda_pin: I2C data pin
//   - int_pin: Interrupt pin (currently unused)
#ifndef TESTING
imu_mpu6050::imu_mpu6050(const rcl_node_t *node, int scl_pin, int sda_pin, int int_pin){
#else
//imu_mpu6050::imu_mpu6050(int scl_pin, int sda_pin, int int_pin) : dmpReady(false), mpu() {
imu_mpu6050::imu_mpu6050(int scl_pin, int sda_pin, int int_pin){
#endif
    DEBUG_PRINT("Initialiseer IMU op SCL pin %d, SDA pin %d, INT pin %d\n", scl_pin, sda_pin, int_pin);
    mpu = new MPU6050();

    // Initialize I2C communication and MPU6050 sensor (sets dmpReady)
    bool init_ok = initialize(scl_pin, sda_pin);
    if (!init_ok) {
        DEBUG_PRINT("IMU init mislukt, er wordt niets gepubliceerd\n");
    }

#ifndef TESTING

    // Initialize publisher for IMU data on topic "imu/data"
    rcl_ret_t ret = rclc_publisher_init_default(
        &imu_pub,
        node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu/data"
    );  

    if (ret != RCL_RET_OK) {
        DEBUG_PRINT("Fout bij initialiseren IMU publisher: %d\n", ret); // Error initializing IMU publisher
        // Handle error - publisher initialization failed
    }

    if (!sensor_msgs__msg__Imu__init(&imu_msg)) {
        DEBUG_PRINT("Fout bij initialiseren IMU message\n");
    }

    // Initialize and set the frame_id for the IMU message
    rosidl_runtime_c__String__init(&imu_msg.header.frame_id);
    imu_msg.header.frame_id = micro_ros_string_utilities_set(imu_msg.header.frame_id, "imu_link");

    // Covariances (row-major). Non-zero values indicate known/estimated uncertainty.
    // Start with all zeros, then set diagonal variances.
    for (int i = 0; i < 9; i++) {
        imu_msg.orientation_covariance[i] = 0.0;
        imu_msg.angular_velocity_covariance[i] = 0.0;
        imu_msg.linear_acceleration_covariance[i] = 0.0;
    }
    imu_msg.orientation_covariance[0] = 0.02;
    imu_msg.orientation_covariance[4] = 0.02;
    imu_msg.orientation_covariance[8] = 0.02;

    imu_msg.angular_velocity_covariance[0] = 0.03;
    imu_msg.angular_velocity_covariance[4] = 0.03;
    imu_msg.angular_velocity_covariance[8] = 0.03;

    imu_msg.linear_acceleration_covariance[0] = 0.10;
    imu_msg.linear_acceleration_covariance[4] = 0.10;
    imu_msg.linear_acceleration_covariance[8] = 0.10;


#endif
    // Without a working DMP there is nothing to read: no task
    if (!init_ok) {
        return;
    }

    // Create dedicated FreeRTOS task for continuous IMU data reading
    const uint16_t stackSize = 4096 * 2; // Stack size in bytes
    const UBaseType_t priority = 1;   // Task priority
    BaseType_t result = xTaskCreate(
        imuTaskFunction,       // Task function pointer
        "IMU_Task",          // Human-readable task name
        stackSize,             // Stack size
        this,                  // Pass 'this' pointer as parameter
        priority,              // Priority level
        &imuTaskHandle        // Handle to store task reference
    );
    if (result != pdPASS) {
        DEBUG_PRINT("Fout bij aanmaken IMU taak\n"); // Error creating IMU task
        // Handle task creation error appropriately
    }
}

// Destructor: Cleans up ROS resources
imu_mpu6050::~imu_mpu6050() {
    if (imuTaskHandle != nullptr) {
        vTaskDelete(imuTaskHandle);
    }
#ifndef TESTING
    // Clean up publisher and release resources
    sensor_msgs__msg__Imu__fini(&imu_msg);
    rcl_publisher_fini(&imu_pub, nullptr);  
#endif
}

// Static task function for FreeRTOS - continuously updates IMU data
// This runs in a separate thread on the ESP32
void imu_mpu6050::imuTaskFunction(void* parameter) {
    // Cast void pointer back to imu_mpu6050 object
    imu_mpu6050* imu = static_cast<imu_mpu6050*>(parameter);
    while (true) {
#ifdef TESTING
        vTaskDelay(500/ portTICK_PERIOD_MS); 
#else
        vTaskDelay(IMU_READ_PERIOD_MS / portTICK_PERIOD_MS); // DMP delivers ~100Hz
#endif

        imu->update(); // Update IMU readings
    }
}

// Initialize I2C communication and configure MPU6050 DMP (Digital Motion Processor)
bool imu_mpu6050::initialize(int scl_pin, int sda_pin, int speed) {
    // Initialize I2C with custom pins and speed
    Wire.begin(sda_pin, scl_pin, speed);
    
    // Initialize MPU6050 sensor
    mpu->initialize();

    if(mpu->testConnection() == false){
        // Also printed without DEBUG_IMU: a wrong ID points to a clone chip or wrong I2C address
        Serial.printf("IMU: MPU6050 not found on I2C 0x68 (device ID 0x%02X)\n", mpu->getDeviceID());
        return false;
    }
    else {
        DEBUG_PRINT("MPU6050 connection successful\n");
    }

    // Initialize DMP (Digital Motion Processor) for sensor fusion
    devStatus = mpu->dmpInitialize();

    /* Supply your gyro offsets here, scaled for min sensitivity */
    mpu->setXGyroOffset(0);
    mpu->setYGyroOffset(0);
    mpu->setZGyroOffset(0);
    mpu->setXAccelOffset(0);
    mpu->setYAccelOffset(0);
    mpu->setZAccelOffset(0);


    /* Making sure it worked (returns 0 if so) */ 
    if (devStatus == 0) {
        mpu->CalibrateAccel(6);  // Calibration Time: generate offsets and calibrate our MPU6050
        mpu->CalibrateGyro(6);

        DEBUG_PRINT("These are the Active offsets:\n");
        mpu->PrintActiveOffsets();
        DEBUG_PRINT("Enabling DMP...\n");   //Turning ON DMP

        mpu->setDMPEnabled(true); 
        mpuIntStatus = mpu->getIntStatus();
        /* Set the DMP Ready flag so the main loop() function knows it is okay to use it */

        DEBUG_PRINT("DMP ready\n");
        dmpReady = true;
        packetSize = mpu->dmpGetFIFOPacketSize(); //Get expected DMP packet size for later comparison
    } else {
        DEBUG_PRINT("DMP Initialization failed (code %d)\n", devStatus);
        return false;
    }
    return true;
}

// Test if MPU6050 is connected and responding
bool imu_mpu6050::testConnection() {
    return mpu->testConnection();
}

// Publish IMU data to ROS topic
// Returns: RCL_RET_OK on success, RCL_RET_ERROR on failure
#ifndef TESTING
rcl_ret_t imu_mpu6050::publish() {

    // Nothing to publish without a working IMU (prevents publishing a fake yaw of 0)
    if (!dmpReady || !haveData) {
        return RCL_RET_OK;
    }

    // Take a consistent copy of the data written by the IMU task
    Quaternion q_c;
    VectorInt16 aa_c, gg_c;
    portENTER_CRITICAL(&dataMux);
    q_c = q;
    aa_c = aa;
    gg_c = gg;
    portEXIT_CRITICAL(&dataMux);

    // Linear acceleration in sensor frame (m/s^2), gravity included (REP-145)
    imu_msg.linear_acceleration.x = aa_c.x / DMP_ACCEL_LSB_PER_G * EARTH_GRAVITY_MS2;
    imu_msg.linear_acceleration.y = aa_c.y / DMP_ACCEL_LSB_PER_G * EARTH_GRAVITY_MS2;
    imu_msg.linear_acceleration.z = aa_c.z / DMP_ACCEL_LSB_PER_G * EARTH_GRAVITY_MS2;

    // Orientation (quaternion). No magnetometer: yaw is relative to start-up and drifts.
    imu_msg.orientation.x = q_c.x;
    imu_msg.orientation.y = q_c.y;
    imu_msg.orientation.z = q_c.z;
    imu_msg.orientation.w = q_c.w;

    // Angular velocity in rad/s (sensor frame), gyro full scale is 2000 deg/s
    imu_msg.angular_velocity.x = gg_c.x * mpu->get_gyro_resolution() * DEG_TO_RAD;
    imu_msg.angular_velocity.y = gg_c.y * mpu->get_gyro_resolution() * DEG_TO_RAD;
    imu_msg.angular_velocity.z = gg_c.z * mpu->get_gyro_resolution() * DEG_TO_RAD;

    // Set timestamp from synchronized micro-ROS epoch time
    int64_t now_ms = rmw_uros_epoch_millis();
    if (now_ms <= 0) {
        now_ms = static_cast<int64_t>(millis());
    }
    imu_msg.header.stamp.sec = static_cast<int32_t>(now_ms / 1000);
    imu_msg.header.stamp.nanosec = static_cast<uint32_t>((now_ms % 1000) * 1000000ULL);

    // Publish message to ROS topic
    return rcl_publish(&imu_pub, &imu_msg, nullptr);

}
#endif

// Update internal IMU data (called by FreeRTOS task)
// Does not publish - only updates internal state
void imu_mpu6050::update(){

    if (!dmpReady){
        return;
    }
    /* Read the latest packet from the FIFO */
    if (mpu->dmpGetCurrentFIFOPacket(fifoBuffer)) {
        Quaternion q_l;
        VectorFloat gravity_l;
        VectorInt16 aa_l, gg_l;
        float ypr_l[3];

        mpu->dmpGetQuaternion(&q_l, fifoBuffer);
        mpu->dmpGetGravity(&gravity_l, &q_l);
        mpu->dmpGetAccel(&aa_l, fifoBuffer);
        mpu->dmpGetGyro(&gg_l, fifoBuffer);
        mpu->dmpGetYawPitchRoll(ypr_l, &q_l, &gravity_l);

        portENTER_CRITICAL(&dataMux);
        q = q_l;
        gravity = gravity_l;
        aa = aa_l;
        gg = gg_l;
        ypr[0] = ypr_l[0]; ypr[1] = ypr_l[1]; ypr[2] = ypr_l[2];
        haveData = true;
        portEXIT_CRITICAL(&dataMux);

#if defined(DEBUG_IMU_AQUISITION)
        static uint32_t last_print = 0;
        if (millis() - last_print >= 500) {   // limit serial output to 2Hz
            last_print = millis();
            DEBUG_PRINT("quat w,x,y,z: %.3f, %.3f, %.3f, %.3f\n", q_l.w, q_l.x, q_l.y, q_l.z);
            DEBUG_PRINT("accel m/s2: %.2f, %.2f, %.2f\n",
                aa_l.x / DMP_ACCEL_LSB_PER_G * EARTH_GRAVITY_MS2,
                aa_l.y / DMP_ACCEL_LSB_PER_G * EARTH_GRAVITY_MS2,
                aa_l.z / DMP_ACCEL_LSB_PER_G * EARTH_GRAVITY_MS2);
            DEBUG_PRINT("gyro rad/s: %.3f, %.3f, %.3f\n",
                gg_l.x * mpu->get_gyro_resolution() * DEG_TO_RAD,
                gg_l.y * mpu->get_gyro_resolution() * DEG_TO_RAD,
                gg_l.z * mpu->get_gyro_resolution() * DEG_TO_RAD);
            DEBUG_PRINT("ypr deg: %.1f, %.1f, %.1f\n\n", ypr_l[0] * RAD_TO_DEG, ypr_l[1] * RAD_TO_DEG, ypr_l[2] * RAD_TO_DEG);
        }
#endif
    }
}

// Get roll angle in radians
float imu_mpu6050::getRoll(){
    portENTER_CRITICAL(&dataMux);
    float v = ypr[2];
    portEXIT_CRITICAL(&dataMux);
    return v;
}

// Get pitch angle in radians
float imu_mpu6050::getPitch(){
    portENTER_CRITICAL(&dataMux);
    float v = ypr[1];
    portEXIT_CRITICAL(&dataMux);
    return v;
}

// Get yaw angle in radians
float imu_mpu6050::getYaw(){
    portENTER_CRITICAL(&dataMux);
    float v = ypr[0];
    portEXIT_CRITICAL(&dataMux);
    return v;
}       

VectorFloat imu_mpu6050::getGravity(){
    portENTER_CRITICAL(&dataMux);
    VectorFloat g = gravity;
    portEXIT_CRITICAL(&dataMux);
    return g;
}