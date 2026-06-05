
#include "odrive_main.h"
#include <algorithm>

#include <algorithm>
#include "communication/interface_can.hpp"
#include <cstring>
extern ODriveCAN* odCAN;

Controller::Controller(Config_t& config) :
    config_(config)
{
    update_filter_gains();
}

void Controller::reset() {
    pos_setpoint_ = 0.0f;
    vel_setpoint_ = 0.0f;
    vel_integrator_torque_ = 0.0f;
    torque_setpoint_ = 0.0f;
}

void Controller::set_error(Error error) {
    error_ |= error;
    axis_->error_ |= Axis::ERROR_CONTROLLER_FAILED;
}

//--------------------------------
// Command Handling
//--------------------------------


bool Controller::select_encoder(size_t encoder_num) {
    if (encoder_num < AXIS_COUNT) {
        Axis* ax = axes[encoder_num];
        pos_estimate_circular_src_ = &ax->encoder_.pos_circular_;
        pos_wrap_src_ = &config_.circular_setpoint_range;
        pos_estimate_linear_src_ = &ax->encoder_.pos_estimate_;
        pos_estimate_valid_src_ = &ax->encoder_.pos_estimate_valid_;
        vel_estimate_src_ = &ax->encoder_.vel_estimate_;
        vel_estimate_valid_src_ = &ax->encoder_.vel_estimate_valid_;
        return true;
    } else {
        return set_error(Controller::ERROR_INVALID_LOAD_ENCODER), false;
    }
}

void Controller::move_to_pos(float goal_point) {
    axis_->trap_traj_.planTrapezoidal(goal_point, pos_setpoint_, vel_setpoint_,
                                 axis_->trap_traj_.config_.vel_limit,
                                 axis_->trap_traj_.config_.accel_limit,
                                 axis_->trap_traj_.config_.decel_limit);
    axis_->trap_traj_.t_ = 0.0f;
    trajectory_done_ = false;
}

void Controller::move_incremental(float displacement, bool from_input_pos = true){
    if(from_input_pos){
        input_pos_ += displacement;
    } else{
        input_pos_ = pos_setpoint_ + displacement;
    }

    input_pos_updated();
}

void Controller::start_anticogging_calibration() {
    // Ensure the cogging map was correctly allocated earlier and that the motor is capable of calibrating
    if (axis_->error_ == Axis::ERROR_NONE) {
        config_.anticogging.calib_anticogging = true;
    }
}


/*
 * This anti-cogging implementation iterates through each encoder position,
 * waits for zero velocity & position error,
 * then samples the current required to maintain that position.
 * 
 * This holding current is added as a feedforward term in the control loop.
 */
bool Controller::anticogging_calibration(float pos_estimate, float vel_estimate) {
    float pos_err = input_pos_ - pos_estimate;
    if (std::abs(pos_err) <= config_.anticogging.calib_pos_threshold / (float)axis_->encoder_.config_.cpr &&
        std::abs(vel_estimate) < config_.anticogging.calib_vel_threshold / (float)axis_->encoder_.config_.cpr) {
        config_.anticogging.cogging_map[std::clamp<uint32_t>(config_.anticogging.index++, 0, 3600)] = vel_integrator_torque_;
    }
    if (config_.anticogging.index < 3600) {
        config_.control_mode = CONTROL_MODE_POSITION_CONTROL;
        input_pos_ = config_.anticogging.index * axis_->encoder_.getCoggingRatio();
        input_vel_ = 0.0f;
        input_torque_ = 0.0f;
        input_pos_updated();
        return false;
    } else {
        config_.anticogging.index = 0;
        config_.control_mode = CONTROL_MODE_POSITION_CONTROL;
        input_pos_ = 0.0f;  // Send the motor home
        input_vel_ = 0.0f;
        input_torque_ = 0.0f;
        input_pos_updated();
        anticogging_valid_ = true;
        config_.anticogging.calib_anticogging = false;
        return true;
    }
}

void Controller::update_filter_gains() {
    float bandwidth = std::min(config_.input_filter_bandwidth, 0.25f * current_meas_hz);
    input_filter_ki_ = 2.0f * bandwidth;  // basic conversion to discrete time
    input_filter_kp_ = 0.25f * (input_filter_ki_ * input_filter_ki_); // Critically damped
}

static float limitVel(const float vel_limit, const float vel_estimate, const float vel_gain, const float torque) {
    float Tmax = (vel_limit - vel_estimate) * vel_gain;
    float Tmin = (-vel_limit - vel_estimate) * vel_gain;
    return std::clamp(torque, Tmin, Tmax);
}

bool Controller::update(float* torque_setpoint_output) {
    float* pos_estimate_linear = (pos_estimate_valid_src_ && *pos_estimate_valid_src_)
            ? pos_estimate_linear_src_ : nullptr;
    float* pos_estimate_circular = (pos_estimate_valid_src_ && *pos_estimate_valid_src_)
            ? pos_estimate_circular_src_ : nullptr;
    float* vel_estimate_src = (vel_estimate_valid_src_ && *vel_estimate_valid_src_)
            ? vel_estimate_src_ : nullptr;

    // Calib_anticogging is only true when calibration is occurring, so we can't block anticogging_pos
    float anticogging_pos = axis_->encoder_.pos_estimate_ / axis_->encoder_.getCoggingRatio();
    if (config_.anticogging.calib_anticogging) {
        if (!axis_->encoder_.pos_estimate_valid_ || !axis_->encoder_.vel_estimate_valid_) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        // non-blocking
        anticogging_calibration(axis_->encoder_.pos_estimate_, axis_->encoder_.vel_estimate_);
    }

    // TODO also enable circular deltas for 2nd order filter, etc.
    if (config_.circular_setpoints) {
        // Keep pos setpoint from drifting
        input_pos_ = fmodf_pos(input_pos_, config_.circular_setpoint_range);
    }

    // Update inputs
    switch (config_.input_mode) {
        case INPUT_MODE_INACTIVE: {
            // do nothing
        } break;
        case INPUT_MODE_PASSTHROUGH: {
            pos_setpoint_ = input_pos_;
            vel_setpoint_ = input_vel_;
            torque_setpoint_ = input_torque_; 
        } break;
        case INPUT_MODE_VEL_RAMP: {
            float max_step_size = std::abs(current_meas_period * config_.vel_ramp_rate);
            float full_step = input_vel_ - vel_setpoint_;
            float step = std::clamp(full_step, -max_step_size, max_step_size);

            vel_setpoint_ += step;
            torque_setpoint_ = (step / current_meas_period) * config_.inertia;
        } break;
        case INPUT_MODE_TORQUE_RAMP: {
            float max_step_size = std::abs(current_meas_period * config_.torque_ramp_rate);
            float full_step = input_torque_ - torque_setpoint_;
            float step = std::clamp(full_step, -max_step_size, max_step_size);

            torque_setpoint_ += step;
        } break;
        case INPUT_MODE_POS_FILTER: {
            // 2nd order pos tracking filter
            float delta_pos = input_pos_ - pos_setpoint_; // Pos error
            float delta_vel = input_vel_ - vel_setpoint_; // Vel error
            float accel = input_filter_kp_*delta_pos + input_filter_ki_*delta_vel; // Feedback
            torque_setpoint_ = accel * config_.inertia; // Accel
            vel_setpoint_ += current_meas_period * accel; // delta vel
            pos_setpoint_ += current_meas_period * vel_setpoint_; // Delta pos
        } break;
        case INPUT_MODE_MIRROR: {
            if (config_.axis_to_mirror < AXIS_COUNT) {
                pos_setpoint_ = axes[config_.axis_to_mirror]->encoder_.pos_estimate_ * config_.mirror_ratio;
                vel_setpoint_ = axes[config_.axis_to_mirror]->encoder_.vel_estimate_ * config_.mirror_ratio;
            } else {
                set_error(ERROR_INVALID_MIRROR_AXIS);
                return false;
            }
        } break;
        // case INPUT_MODE_MIX_CHANNELS: {
        //     // NOT YET IMPLEMENTED
        // } break;
        case INPUT_MODE_TRAP_TRAJ: {
            if(input_pos_updated_){
                move_to_pos(input_pos_);
                input_pos_updated_ = false;
            }
            // Avoid updating uninitialized trajectory
            if (trajectory_done_)
                break;
            
            if (axis_->trap_traj_.t_ > axis_->trap_traj_.Tf_) {
                // Drop into position control mode when done to avoid problems on loop counter delta overflow
                config_.control_mode = CONTROL_MODE_POSITION_CONTROL;
                pos_setpoint_ = input_pos_;
                vel_setpoint_ = 0.0f;
                torque_setpoint_ = 0.0f;
                trajectory_done_ = true;
            } else {
                TrapezoidalTrajectory::Step_t traj_step = axis_->trap_traj_.eval(axis_->trap_traj_.t_);
                pos_setpoint_ = traj_step.Y;
                vel_setpoint_ = traj_step.Yd;
                torque_setpoint_ = traj_step.Ydd * config_.inertia;
                axis_->trap_traj_.t_ += current_meas_period;
            }
            anticogging_pos = pos_setpoint_; // FF the position setpoint instead of the pos_estimate
        } break;
        case INPUT_MODE_TORQUE_SINE: {
            // Sine torque injection: torque = A·sin(2π·F·t)
            // t increments by 1/500 s every SINE_DIV control-loop ticks (500 Hz rate).
            // sine_phase_, sine_div_count_, sine_cycles_done_ are member variables,
            // so they persist across all calls into this case.
            // Runs sine_num_cycles_ complete cycles then sets sine_running_=false.
            config_.control_mode = CONTROL_MODE_TORQUE_CONTROL;
            if (!sine_running_) {
                torque_setpoint_ = 0.0f;
                break;
            }
            const uint32_t SINE_DIV = (uint32_t)(current_meas_hz / 500.0f + 0.5f); // = 16
            if (++sine_div_count_ < SINE_DIV) {
                break; // hold torque until next 500 Hz tick
            }
            sine_div_count_ = 0;

            torque_setpoint_ = torque_dc_bias_ + sine_amplitude_ * sinf(sine_phase_);
            if (config_.torque_use_other_axis) {
                // 巧妙计算另一个轴的索引：当前是 0 就找 1，当前是 1 就找 0
                size_t other_axis_num = 1 - axis_->axis_num_;

                if (other_axis_num < AXIS_COUNT) {
                    // 直接把计算好的力矩，塞给另一个轴的 input_torque_
                    axes[other_axis_num]->controller_.input_torque_ = torque_setpoint_*0.75;
                }
            }
            sine_phase_ += 2.0f * M_PI * sine_freq_ * (1.0f / 500.0f);
            if (sine_phase_ >= 2.0f * M_PI) {
                sine_phase_ -= 2.0f * M_PI;
                if (++sine_cycles_done_ >= sine_num_cycles_) {
                    sine_running_ = false;
                    sine_cycles_done_ = 0;
                    sine_phase_ = 0.0f;
                    torque_setpoint_ = 0.0f;
                    if (config_.torque_use_other_axis) {
                        // 巧妙计算另一个轴的索引：当前是 0 就找 1，当前是 1 就找 0
                        size_t other_axis_num = 1 - axis_->axis_num_;

                        if (other_axis_num < AXIS_COUNT) {
                            // 直接把计算好的力矩，塞给另一个轴的 input_torque_
                            axes[other_axis_num]->controller_.input_torque_ = torque_setpoint_*0.75;
                        }
                    }
                }
            }
        } break;
        case INPUT_MODE_TORQUE_CHIRP: {
            // Linear chirp: T(t) = A·sin(φ(t))
            // f(t) = f_start + (f_end - f_start) * t / T_dur  (instantaneous frequency)
            // φ accumulates as: dφ = 2π·f(t)·dt  at 500 Hz
            config_.control_mode = CONTROL_MODE_TORQUE_CONTROL;
            if (!chirp_running_) {
                torque_setpoint_ = 0.0f;
                break;
            }
            const uint32_t CHIRP_DIV = (uint32_t)(current_meas_hz / 500.0f + 0.5f); // = 16
            if (++chirp_div_count_ < CHIRP_DIV) {
                break;
            }
            chirp_div_count_ = 0;

            const float dt = 1.0f / 500.0f;
            float t = chirp_time_;
            float T_dur = (chirp_duration_ > 0.0f) ? chirp_duration_ : 1.0f;
            float f_inst = chirp_freq_start_ + (chirp_freq_end_ - chirp_freq_start_) * (t / T_dur);

            torque_setpoint_ = torque_dc_bias_ + chirp_amplitude_ * sinf(chirp_phase_acc_);
            if (config_.torque_use_other_axis) {
                size_t other_axis_num = 1 - axis_->axis_num_;
                if (other_axis_num < AXIS_COUNT) {
                    axes[other_axis_num]->controller_.input_torque_ = torque_setpoint_ * 0.75f;
                }
            }

            chirp_phase_acc_ += 2.0f * M_PI * f_inst * dt;
            chirp_time_ += dt;

            if (chirp_time_ >= T_dur) {
                chirp_running_ = false;
                chirp_time_ = 0.0f;
                chirp_phase_acc_ = 0.0f;
                torque_setpoint_ = 0.0f;
                if (config_.torque_use_other_axis) {
                    size_t other_axis_num = 1 - axis_->axis_num_;
                    if (other_axis_num < AXIS_COUNT) {
                        axes[other_axis_num]->controller_.input_torque_ = 0.0f;
                    }
                }
            }
        } break;
        //lyy
        case INPUT_MODE_IMPEDANCE: {
            // 1. 强制底层为纯扭矩模式
            config_.control_mode = CONTROL_MODE_TORQUE_CONTROL;
            testpoint_ = 1;

            // 【新增安全保护】获取配置的减速比，防止除以 0 导致单片机宕机
            float m_gear = (config_.master_gear_ratio != 0.0f) ? config_.master_gear_ratio : 1.0f;
            float s_gear = (config_.slave_gear_ratio  != 0.0f) ? config_.slave_gear_ratio  : 1.0f;
            testpoint_ += 10*m_gear;

            // 2. 读取当前轴的反馈
            std::optional<float> pos_estimate = axis_->encoder_.pos_estimate_;
            std::optional<float> vel_estimate = axis_->encoder_.vel_estimate_;

            // 如果传感器没准备好，立刻切断动力
            if (!pos_estimate.has_value() || !vel_estimate.has_value()) {
                torque_setpoint_ = 0.0f;
                testpoint_ = -100;
                break; 
            }
            
            // 使用配置的主板减速比 (m_gear) 换算关节端位置和速度
            knee_pos_estimated_ = (*pos_estimate / m_gear) * 360.0f - joint_zero_offset_;
            knee_vel_estimated_ = (*vel_estimate / m_gear) * 360.0f;
            
            // 3. 计算偏差
            float pos_error = knee_pos_setpoint_ - knee_pos_estimated_;
            float vel_error = knee_vel_setpoint_ - knee_vel_estimated_;

            // 4. 阻抗公式计算总扭矩 (这是关节输出端需要的总扭矩)
            float total_torque = (config_.kp_impedance * pos_error) +
                                 (config_.kd_impedance * vel_error) +
                                 torque_ff_;
            testpoint_ += total_torque;
            // 5. 绝对安全限幅
            if (total_torque > max_impedance_torque_) {
                total_torque = max_impedance_torque_;
            } else if (total_torque < -max_impedance_torque_) {
                total_torque = -max_impedance_torque_;
            }

            // 6. 轮系力矩按比例切分，并折算到电机转子端
            // 计算逻辑：(总力矩 * 分配比例) / 各自的减速比
            float master_motor_torque = (total_torque * 0.43f) / m_gear; 
            float slave_motor_torque  = (total_torque * 0.57f) / s_gear; 

            // 7. 本地 (主板) 执行属于自己的力矩
            if (config_.torque_use_can) {
                // 双电机模式：主板只出自己的那份力
                torque_setpoint_ = master_motor_torque;
            } else {
                // 单电机模式：主板独自承担所有力矩（全折算给主电机）
                torque_setpoint_ = total_torque / m_gear;
            }
            vel_setpoint_ = 0.0f; // 清零，防止速度前馈作祟

            // 8. 通过 CAN 将剩下的力矩发给从板
            if (config_.torque_use_can) {
                can_Message_t txmsg;
                uint32_t slave_node_id = 1; 
                
                txmsg.id = (slave_node_id << 5) | 0x00E; 
                txmsg.isExt = false;
                txmsg.len = 4; 
                
                // 发送计算好的从板电机力矩
                std::memcpy(&txmsg.buf[0], &slave_motor_torque, sizeof(slave_motor_torque));
                
                if (odCAN != nullptr) {
                    odCAN->write(txmsg);
                }
            }
            // 9. 【新增】板内跨轴协同：将从机力矩发给另一个轴
            if (config_.torque_use_other_axis) {
                // 巧妙计算另一个轴的索引：当前是 0 就找 1，当前是 1 就找 0
                size_t other_axis_num = 1 - axis_->axis_num_;

                if (other_axis_num < AXIS_COUNT) {
                    // 直接把计算好的力矩，塞给另一个轴的 input_torque_
                    axes[other_axis_num]->controller_.input_torque_ = slave_motor_torque;
                }
            }
            break; 
        }
        default: {
            set_error(ERROR_INVALID_INPUT_MODE);
            return false;
        }
        
    }



    // Position control
    // TODO Decide if we want to use encoder or pll position here
    float gain_scheduling_multiplier = 1.0f;
    float vel_des = vel_setpoint_;
    if (config_.control_mode >= CONTROL_MODE_POSITION_CONTROL) {
        float pos_err;

        if (config_.circular_setpoints) {
            if(!pos_estimate_circular) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            // Keep pos setpoint from drifting
            pos_setpoint_ = fmodf_pos(pos_setpoint_, *pos_wrap_src_);
            // Circular delta
            pos_err = pos_setpoint_ - *pos_estimate_circular;
            pos_err = wrap_pm(pos_err, 0.5f * *pos_wrap_src_);
        } else {
            if(!pos_estimate_linear) {
                set_error(ERROR_INVALID_ESTIMATE);
                return false;
            }
            pos_err = pos_setpoint_ - *pos_estimate_linear;
        }

        vel_des += config_.pos_gain * pos_err;
        // V-shaped gain shedule based on position error
        float abs_pos_err = std::abs(pos_err);
        if (config_.enable_gain_scheduling && abs_pos_err <= config_.gain_scheduling_width) {
            gain_scheduling_multiplier = abs_pos_err / config_.gain_scheduling_width;
        }
    }

    // Velocity limiting
    float vel_lim = config_.vel_limit;
    if (config_.enable_vel_limit) {
        vel_des = std::clamp(vel_des, -vel_lim, vel_lim);
    }

    // Check for overspeed fault (done in this module (controller) for cohesion with vel_lim)
    if (config_.enable_overspeed_error) {  // 0.0f to disable
        if (!vel_estimate_src) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        if (std::abs(*vel_estimate_src) > config_.vel_limit_tolerance * vel_lim) {
            set_error(ERROR_OVERSPEED);
            return false;
        }
    }

    // TODO: Change to controller working in torque units
    // Torque per amp gain scheduling (ACIM)
    float vel_gain = config_.vel_gain;
    float vel_integrator_gain = config_.vel_integrator_gain;
    if (axis_->motor_.config_.motor_type == Motor::MOTOR_TYPE_ACIM) {
        float effective_flux = axis_->motor_.current_control_.acim_rotor_flux;
        float minflux = axis_->motor_.config_.acim_gain_min_flux;
        if (fabsf(effective_flux) < minflux)
            effective_flux = std::copysignf(minflux, effective_flux);
        vel_gain /= effective_flux;
        vel_integrator_gain /= effective_flux;
        // TODO: also scale the integral value which is also changing units.
        // (or again just do control in torque units)
    }

    // Velocity control
    float torque = torque_setpoint_;

    // Anti-cogging is enabled after calibration
    // We get the current position and apply a current feed-forward
    // ensuring that we handle negative encoder positions properly (-1 == motor->encoder.encoder_cpr - 1)
    if (anticogging_valid_ && config_.anticogging.anticogging_enabled) {
        torque += config_.anticogging.cogging_map[std::clamp(mod((int)anticogging_pos, 3600), 0, 3600)];
    }

    float v_err = 0.0f;
    if (config_.control_mode >= CONTROL_MODE_VELOCITY_CONTROL) {
        if (!vel_estimate_src) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }

        v_err = vel_des - *vel_estimate_src;
        torque += (vel_gain * gain_scheduling_multiplier) * v_err;

        // Velocity integral action before limiting
        torque += vel_integrator_torque_;
    }

    // Velocity limiting in current mode
    if (config_.control_mode < CONTROL_MODE_VELOCITY_CONTROL && config_.enable_current_mode_vel_limit) {
        if (!vel_estimate_src) {
            set_error(ERROR_INVALID_ESTIMATE);
            return false;
        }
        torque = limitVel(config_.vel_limit, *vel_estimate_src, vel_gain, torque);
    }

    // Torque limiting
    bool limited = false;
    float Tlim = axis_->motor_.max_available_torque();
    if (torque > Tlim) {
        limited = true;
        torque = Tlim;
    }
    if (torque < -Tlim) {
        limited = true;
        torque = -Tlim;
    }

    // Velocity integrator (behaviour dependent on limiting)
    if (config_.control_mode < CONTROL_MODE_VELOCITY_CONTROL) {
        // reset integral if not in use
        vel_integrator_torque_ = 0.0f;
    } else {
        if (limited) {
            // TODO make decayfactor configurable
            vel_integrator_torque_ *= 0.99f;
        } else {
            vel_integrator_torque_ += ((vel_integrator_gain * gain_scheduling_multiplier) * current_meas_period) * v_err;
        }
    }

    if (torque_setpoint_output) *torque_setpoint_output = torque;
    return true;
}
