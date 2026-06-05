#ifndef __CONTROLLER_HPP
#define __CONTROLLER_HPP

#ifndef __ODRIVE_MAIN_H
#error "This file should not be included directly. Include odrive_main.h instead."
#endif

class Controller : public ODriveIntf::ControllerIntf {
public:
    typedef struct {
        uint32_t index = 0;
        float cogging_map[3600];
        bool pre_calibrated = false;
        bool calib_anticogging = false;
        float calib_pos_threshold = 1.0f;
        float calib_vel_threshold = 1.0f;
        float cogging_ratio = 1.0f;
        bool anticogging_enabled = true;
    } Anticogging_t;

    struct Config_t {
        ControlMode control_mode = CONTROL_MODE_POSITION_CONTROL;  //see: ControlMode_t
        InputMode input_mode = INPUT_MODE_PASSTHROUGH;             //see: InputMode_t
        float pos_gain = 20.0f;                  // [(turn/s) / turn]
        float vel_gain = 1.0f / 6.0f;            // [Nm/(turn/s)]
        // float vel_gain = 0.2f / 200.0f,       // [Nm/(rad/s)] <sensorless example>
        float vel_integrator_gain = 2.0f / 6.0f; // [Nm/(turn/s * s)]
        float vel_limit = 2.0f;                  // [turn/s] Infinity to disable.
        float vel_limit_tolerance = 1.2f;        // ratio to vel_lim. Infinity to disable.
        float vel_ramp_rate = 1.0f;              // [(turn/s) / s]
        float torque_ramp_rate = 0.01f;          // Nm / sec
        bool circular_setpoints = false;
        float circular_setpoint_range = 1.0f; // Circular range when circular_setpoints is true. [turn]
        float inertia = 0.0f;                 // [Nm/(turn/s^2)]
        float input_filter_bandwidth = 2.0f;  // [1/s]
        float homing_speed = 0.25f;           // [turn/s]
        Anticogging_t anticogging;
        float gain_scheduling_width = 10.0f;
        bool enable_gain_scheduling = false;
        bool enable_vel_limit = true;
        bool enable_overspeed_error = true;
        bool enable_current_mode_vel_limit = true;  // enable velocity limit in current control mode (requires a valid velocity estimator)
        uint8_t axis_to_mirror = -1;
        float mirror_ratio = 1.0f;
        uint8_t load_encoder_axis = -1;  // default depends on Axis number and is set in load_configuration()
        float kp_impedance = 0.0f ;     // 虚拟弹簧刚度 (Kp)
        float kd_impedance = 0.0f ;     // 虚拟阻尼 (Kd)
        bool torque_use_can = false;
        bool torque_use_other_axis = false;
        bool is_imu_aligned = false;
        float master_gear_ratio = 7.5f;
        float slave_gear_ratio = 10.0f;
        uint8_t torque_axis = -1;
        // custom setters
        Controller* parent;
        void set_input_filter_bandwidth(float value) { input_filter_bandwidth = value; parent->update_filter_gains(); }
    };

    explicit Controller(Config_t& config);
    void reset();
    void set_error(Error error);

    constexpr void input_pos_updated() {
        input_pos_updated_ = true;
    }

    bool select_encoder(size_t encoder_num);

    // Trajectory-Planned control
    void move_to_pos(float goal_point);
    void move_incremental(float displacement, bool from_goal_point);
    
    // TODO: make this more similar to other calibration loops
    void start_anticogging_calibration();
    bool anticogging_calibration(float pos_estimate, float vel_estimate);

    void update_filter_gains();
    bool update(float* torque_setpoint);

    Config_t& config_;
    Axis* axis_ = nullptr; // set by Axis constructor

    Error error_ = ERROR_NONE;

    float* pos_estimate_linear_src_ = nullptr;
    float* pos_estimate_circular_src_ = nullptr;
    bool* pos_estimate_valid_src_ = nullptr;
    float* vel_estimate_src_ = nullptr;
    bool* vel_estimate_valid_src_ = nullptr;
    float* pos_wrap_src_ = nullptr; 


    float pos_setpoint_ = 0.0f; // [turns]
    float vel_setpoint_ = 0.0f; // [turn/s]
    // float vel_setpoint = 800.0f; <sensorless example>
    float vel_integrator_torque_ = 0.0f;    // [Nm]
    float torque_setpoint_ = 0.0f;  // [Nm]

    float input_pos_ = 0.0f;     // [turns]
    float input_vel_ = 0.0f;     // [turn/s]
    float input_torque_ = 0.0f;  // [Nm]
    float input_filter_kp_ = 0.0f;
    float input_filter_ki_ = 0.0f;

    bool input_pos_updated_ = false;
    
    bool trajectory_done_ = true;

    bool anticogging_valid_ = false;

    // custom setters
    void set_input_pos(float value) { input_pos_ = value; input_pos_updated(); }
        //lyy 
    // --- ESP32 传入的阻抗控制参数 ---
    float knee_pos_estimated_ = 0.0f;//电机位置转换成膝关节角度
    float knee_vel_estimated_ = 0.0f;//电机速度转换成膝关节速度
    float torque_ff_ = 0.0f;  
    float knee_pos_setpoint_ = 0.0f;
    float knee_vel_setpoint_ = 0.0f;
    float joint_zero_offset_ = 0.0f;      // 前馈力矩 (用于重力补偿或蹬地爆发)
    bool torque_use_can_ = false;
    bool torque_use_other_axis_ = false;
    bool is_imu_aligned_ = false;
    float master_gear_ratio_ = 7.5f;
    float slave_gear_ratio_ = 10.0f;
    float testpoint_ = 0.0f;
    

    // DC bias shared by sine and chirp modes to preload the joint and remove backlash
    float torque_dc_bias_ = 0.0f;      // [Nm] constant offset added to sine/chirp output

    // Sine wave torque injection for bandwidth testing
    float sine_freq_ = 1.0f;           // [Hz] test frequency, 0.5-30
    float sine_amplitude_ = 0.0f;      // [Nm] torque amplitude
    uint32_t sine_num_cycles_ = 20;    // total cycles to run
    float sine_phase_ = 0.0f;          // [rad] readonly - current phase
    uint32_t sine_cycles_done_ = 0;    // readonly - completed cycles
    bool sine_running_ = false;        // write True to start; auto-clears when done
    uint32_t sine_div_count_ = 0;      // internal 8kHz->500Hz divider counter

    // Chirp (linear frequency sweep) torque injection for system identification
    float chirp_freq_start_ = 1.0f;    // [Hz] sweep start frequency
    float chirp_freq_end_ = 50.0f;     // [Hz] sweep end frequency
    float chirp_duration_ = 10.0f;     // [s]  total sweep duration
    float chirp_amplitude_ = 0.0f;     // [Nm] torque amplitude
    bool chirp_running_ = false;       // write True to start; auto-clears when done
    float chirp_time_ = 0.0f;          // [s]  readonly - elapsed time within sweep
    float chirp_phase_acc_ = 0.0f;     // [rad] readonly - accumulated phase
    uint32_t chirp_div_count_ = 0;     // internal 8kHz->500Hz divider counter


    
    
    // 安全钳位参数 (极度重要，保护齿轮)
    float max_impedance_torque_ = 1.0f; // 允许的最大物理输出扭矩 (Nm)


};

#endif // __CONTROLLER_HPP
