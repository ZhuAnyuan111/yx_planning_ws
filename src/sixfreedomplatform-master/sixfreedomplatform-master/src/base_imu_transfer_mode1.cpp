#include <ros/ros.h>
#include <base_imu_transfer_mode1/imu_syd.h>
#include <base_imu_transfer_mode1/platform_state.h>
#include <base_imu_transfer_mode1/filtered_data.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int8.h>
#include <cmath>
#include <mutex>

class WashoutFilter {
    public:
    ros::NodeHandle nh_;
    
        struct FilterState {
            //lowPass
            double lpf_acc_x = 0.0;
            double lpf_acc_y = 0.0;
            double lpf_wz = 0.0;
            double lpf_yaw_rate = 0.0;
            double lpf_roll = 0.0;
            double lpf_pitch = 0.0;
            //highPass
            double hpf_accx_prev = 0.0;
            double hpf_accy_prev = 0.0;
            double hpf_wz_prev = 0.0;
            double hpf_accx_out = 0.0;
            double hpf_accy_out = 0.0;
            double hpf_wz_out = 0.0;
            //mean average filter params
            std::vector<double> yaw_acc_buffer;
            int ma_window_size = 10;
            double ma_yaw_acc = 0.0;
            // platform state
            double rpy[3] = {0};// roll pitch yaw
            double pos[3] = {0};// x y z
            double yaw_velocity = 0;
            bool yaw_decelerating = false;
            bool yaw_resetting = false;
            double reset_initial_error = 0.0;
            ros::Time reset_start_time;
            bool reset_is_new = true;
            bool mapping_is_new = true;
            double mapping_scope = 0.0;
            ros::Time last_time;
            double critical_error = 0.0;
            double deceleration_start_error = 0.0;
            int prev_fun_id = 0;
            int current_fun_id ;
            ros::Time fun_id_time;
            bool is_trajectory_active = false;
            ros::Time trajectory_start_time;
            double target_roll = 0.0;
            double target_pitch = 0.0;
            double target_yaw = 0.0;
            double initial_roll = 0.0;
            double initial_pitch = 0.0;
            double initial_yaw = 0.0;
            char yaw_reset_type_ = 'T';
            int reset_phase = 0;
            double S_reset_accel = 0.0;
        }state_;

        struct FilterParams {
            double lpf_alpha = 0.2;
            double hpf_alpha = 0.9;
            int ma_window_size = 10;
            double tilt_gain = 0.15;
            double vib_gain = 0.1;
            double max_yaw = 15.0;
            double stop_threshold = 1.5;
            double reset_acceleration = 1.0;
            double reset_deceleration = 1.0;
            double reset_deadzone = 0.05;
            double MAX_YAW_RESET_RATE = 2.5;
            double yaw_mapping_ratio = 0.5;
            double MAX_RESET_TIME_BASE = 10.0;
            double S_reset_totalT_coff = 1.2;
            double initial_reset_time = 5.0;
            double MAX_YAW_RESET_ACCEL = 2.0;
            double MAX_JERK = 2.0;
        }params_;

        // 滞环滤波器
        struct HysteresisFilter {
            double lower_threshold;  // 下阈值(滞环宽度)
            double upper_threshold;  // 上阈值(触发响应的阈值)
            double smooth_factor;    // 平滑因子(0-1)
            double last_output;      // 上一次的输出值
            bool initialized;        // 是否已初始化
        };

        // 初始化滤波器
        void initFilter(HysteresisFilter& filter, 
                        double lower_threshold = 0.05, 
                        double upper_threshold = 0.1, 
                        double smooth_factor = 0.1) {
            filter.lower_threshold = lower_threshold;
            filter.upper_threshold = upper_threshold;
            filter.smooth_factor = smooth_factor;
            filter.last_output = 0.0;
            filter.initialized = false;
        }

        //更新滤波器并返回滤波后的值
        double updateFilter(HysteresisFilter& filter, double new_value) {
            if (!filter.initialized) {
                filter.last_output = new_value;
                filter.initialized = true;
                return new_value;
            }
            
            double delta = new_value - filter.last_output;
            double abs_delta = std::fabs(delta);
            
            if (abs_delta < filter.lower_threshold) {
                // 变化小于下阈值 - 保持输出
                return filter.last_output;
            } else if (abs_delta > filter.upper_threshold) {
                // 变化大于上阈值 - 平滑过渡
                filter.last_output += filter.smooth_factor * delta;
                return filter.last_output;
            } else {
                // 变化在阈值之间 - 保持输出
                return filter.last_output;
            }
        }

        // 重置滤波器状态
        void resetFilter(HysteresisFilter& filter) {
            filter.initialized = false;
        }

        
        //lpf
        double lowPass(double current, double& prev, double alpha) {
            prev = alpha * current + (1 - alpha) * prev;
            return prev;
        }
        // 一阶高通滤波（基于差分方程）
        double highPass(double current, double& prev_in, double& prev_out, double alpha) {
            double output = alpha * (prev_out + current - prev_in);
            prev_in = current;
            prev_out = output;
            return output;
        }
        // movingAverage filter
        double movingAverage(double new_value, std::vector<double>& buffer){
            if(buffer.size() >= buffer.capacity()) {
                buffer.pop_back();
            }
            buffer.insert(buffer.begin(),new_value);
            buffer.erase(buffer.begin());
            buffer.push_back(new_value);
            double sum = 0;
            for(double val : buffer) {
                sum += val;
            }
            return sum / buffer.size();
        }
    
    public:
        ros::Publisher filtered_data_pub;
        ros::Publisher is_yaw_resetting_pub;
        ros::Publisher reset_is_new_pub;
        ros::Publisher is_yaw_mapping_pub;
        ros::Publisher dynamic_gain_pub;
        // ros::Publisher origin_imu_pub;
        std::mutex mutex_;
        
        // 构造函数，初始化节点句柄
        explicit WashoutFilter(ros::NodeHandle& nh) : nh_(nh) {
            filtered_data_pub = nh_.advertise<base_imu_transfer_mode1::filtered_data>("/filtered_Imu_data", 1);
            is_yaw_resetting_pub = nh_.advertise<std_msgs::Bool>("/is_yaw_resetting", 1);
            reset_is_new_pub = nh_.advertise<std_msgs::Bool>("/reset_is_new",1);
            is_yaw_mapping_pub = nh_.advertise<std_msgs::Bool>("/is_yaw_mapping",1);
            dynamic_gain_pub = nh_.advertise<std_msgs::Float64>("/dynamic_gain",1);
            // origin_imu_pub = nh_.advertise<base_imu_transfer_mode1::filtered_data>("/origin_Imu_data", 10);
            nh.param("tilt_gain", params_.tilt_gain, 0.15);
            nh.param("vib_gain", params_.vib_gain, 0.1);
            nh.param("max_yaw", params_.max_yaw, 20.0);
            nh.param("stop_threshold", params_.stop_threshold, 0.1);
            nh.param("lpf_alpha", params_.lpf_alpha, 0.2);
            nh.param("hpf_alpha", params_.hpf_alpha, 0.9);
            nh.param("ma_window_size", params_.ma_window_size, 10);
            nh.param("reset_acceleration", params_.reset_acceleration, 1.0);
            nh.param("reset_deceleration", params_.reset_deceleration, 1.0);
            nh.param("reset_deadzone", params_.reset_deadzone, 0.05);
            nh.param("MAX_YAW_RESET_RATE", params_.MAX_YAW_RESET_RATE, 2.5);
            nh.param("MAX_RESET_TIME_BASE", params_.MAX_RESET_TIME_BASE, 10.0);
            nh.param("yaw_mapping_ratio", params_.yaw_mapping_ratio, 0.5);
            nh.param("S_reset_totalT_coff", params_.S_reset_totalT_coff, 1.2);
            nh.param("initial_reset_time", params_.initial_reset_time, 10.0);
            nh.param("MAX_YAW_RESET_ACCEL", params_.MAX_YAW_RESET_ACCEL, 2.0);
            nh.param("MAX_JERK", params_.MAX_JERK, 2.0);
            std::string yaw_reset_type;
            nh.param<std::string>("yaw_reset_type", yaw_reset_type, "T");
            state_.yaw_reset_type_ = ::toupper(yaw_reset_type[0]);
            if(state_.yaw_reset_type_ != 'T' && state_.yaw_reset_type_ != 'S'&& state_.yaw_reset_type_ != 'Q') {
                ROS_WARN("Invalid yaw_reset_type: %c, default to T", state_.yaw_reset_type_);
                state_.yaw_reset_type_ = 'T';
            }
            ROS_INFO("Using yaw reset curve: %c", state_.yaw_reset_type_);

            // 滞环滤波器参数 (添加新参数)
            double hyst_lower_thresh = 0.05, hyst_upper_thresh = 0.1, hyst_smooth = 0.2;
            nh.param("hyst_lower_thresh", hyst_lower_thresh, 0.05);
            nh.param("hyst_upper_thresh", hyst_upper_thresh, 0.1);
            nh.param("hyst_smooth_factor", hyst_smooth, 0.2);
            // 初始化滤波器 (在参数读取后)
            initFilter(hyst_filter_roll_, hyst_lower_thresh, hyst_upper_thresh, hyst_smooth);
            initFilter(hyst_filter_pitch_, hyst_lower_thresh, hyst_upper_thresh, hyst_smooth);

            state_.lpf_acc_x = 0;
            state_.yaw_acc_buffer.resize(params_.ma_window_size, 0.0);
            state_.last_time = ros::Time::now();

            // ROS_INFO("Washout filter initialized with lpf_alpha=%.2f hpf_alpha=%.2f", 
            //     params_.lpf_alpha, params_.hpf_alpha);
        }

        void process(const base_imu_transfer_mode1::imu_syd& input,
                    base_imu_transfer_mode1::platform_state& output) {
            std_msgs::Bool is_yaw_resetting;
            std_msgs::Bool reset_is_new_msg;
            std_msgs::Bool is_yaw_mapping_msg;
            is_yaw_resetting.data = false;
            is_yaw_mapping_msg.data = false;
            
            std::lock_guard<std::mutex> lock(mutex_);
            const double dt = (ros::Time::now() - state_.last_time).toSec();
            state_.last_time = ros::Time::now();

            const auto filtered_data = applySignalFiltering(input, dt);
            filtered_data_pub.publish(filtered_data);

            state_.pos[0] = params_.vib_gain * filtered_data.hf_accx;
            state_.pos[1] = params_.vib_gain * filtered_data.hf_accy;
            const double wz_vib = params_.vib_gain * filtered_data.hf_wz;

            //check fun_id
            int effective_fun_id = 0;
            {
                // std::lock_guard<std::mutex>lock(mutex_);
                if ((ros::Time::now() - state_.fun_id_time).toSec() < 1.0) {
                    effective_fun_id = state_.current_fun_id;
                }
            }

            if(state_.prev_fun_id ==0 && effective_fun_id ==1) {
                // 进入功能1：从零渐变到目标姿态
                state_.is_trajectory_active = true;
                // ROS_INFO("Trajectory started!!!");
                state_.trajectory_start_time = ros::Time::now();
                state_.initial_roll = 0;
                state_.initial_pitch = 0;
                state_.initial_yaw = 0;
                state_.target_roll = input.roll;
                state_.target_pitch = input.pitch;
                state_.target_yaw = state_.rpy[2];
                } else if(state_.prev_fun_id ==1 && effective_fun_id ==0) {
                state_.is_trajectory_active = true;
                state_.trajectory_start_time = ros::Time::now();
                // ROS_INFO("Trajectory stopped!!!");
                state_.initial_roll = state_.rpy[0];
                state_.initial_pitch = state_.rpy[1];
                state_.initial_yaw = state_.rpy[2];
                state_.target_roll = 0;
                state_.target_pitch = 0;
                state_.target_yaw = 0;
                }

            state_.prev_fun_id = effective_fun_id;
            if(state_.is_trajectory_active) {
                double elapsed_time = (ros::Time::now() - state_.trajectory_start_time).toSec();
		        // ROS_INFO("elspsed_time: %f", elapsed_time);
                if(elapsed_time < params_.initial_reset_time) {
                    double alpha = (1.0 - cos(M_PI * elapsed_time / params_.initial_reset_time)) * 0.5;
                    // 通用插值公式：current = initial + alpha*(target - initial)
                    state_.rpy[0] = state_.initial_roll  + alpha * (state_.target_roll  - state_.initial_roll);
                    state_.rpy[1] = state_.initial_pitch + alpha * (state_.target_pitch - state_.initial_pitch);
                    state_.rpy[2] = state_.initial_yaw   + alpha * (state_.target_yaw   - state_.initial_yaw);
                } else {
                    state_.is_trajectory_active = false;
                    state_.rpy[0] = state_.target_roll;
                    state_.rpy[1] = state_.target_pitch;
                    state_.rpy[2] = state_.target_yaw;
                }
            } else {
                state_.rpy[0] = filtered_data.lf_roll;
                state_.rpy[1] = filtered_data.lf_pitch;
            }

            if(!state_.is_trajectory_active) {
                if(shouldReset(filtered_data.lf_yaw_rate)) {
                    is_yaw_resetting.data = true;
                    state_.yaw_resetting =  true;
                    state_.mapping_is_new = true;
                    if(state_.yaw_reset_type_ == 'T') {
                        handle_yawReset_T_curve(dt);
                    } else if (state_.yaw_reset_type_ == 'Q') {
                        handle_yawReset_QuinticPolynomial(dt);
                    } else {
                        handle_yawReset_S_curve(dt);
                    }
                } else {
                    is_yaw_mapping_msg.data = true;
                    state_.reset_is_new = true;
                    state_.yaw_resetting = false;
                    applyYawMapping(filtered_data.lf_yaw_rate, dt);
                }
            }

            if(state_.current_fun_id == 0) {
                state_.rpy[0] = 0.0;
                state_.rpy[1] = 0.0;
                state_.rpy[2] = 0.0;
            }

            reset_is_new_msg.data = state_.reset_is_new;
            reset_is_new_pub.publish(reset_is_new_msg);
            is_yaw_resetting_pub.publish(is_yaw_resetting);
            is_yaw_mapping_pub.publish(is_yaw_mapping_msg);
             //output
            output.pos_x = state_.pos[0];
            output.pos_y = state_.pos[1];
            output.pos_z = state_.pos[2];
            output.pos_roll = state_.rpy[0];
            output.pos_pitch = state_.rpy[1];
            output.pos_yaw = state_.rpy[2]; 
            output.acc_x = input.lin_acc_x;
            output.acc_y = input.lin_acc_y;
            output.acc_z = input.lin_acc_z;
        }
    
    private:

        HysteresisFilter hyst_filter_roll_;  // roll滞环滤波器
        HysteresisFilter hyst_filter_pitch_;  // pitch滞环滤波器

        base_imu_transfer_mode1::filtered_data applySignalFiltering(
            const base_imu_transfer_mode1::imu_syd& input, double dt) {
            base_imu_transfer_mode1::filtered_data result;

            result.lf_accx = lowPass(input.lin_acc_x, state_.lpf_acc_x, params_.lpf_alpha);
            result.lf_accy = lowPass(input.lin_acc_y, state_.lpf_acc_y, params_.lpf_alpha);
            result.lf_wz = lowPass(input.yaw, state_.lpf_wz, params_.lpf_alpha);
            result.hf_accx = highPass(input.lin_acc_x, state_.hpf_accx_prev, 
                                    state_.hpf_accx_out, params_.hpf_alpha);
            result.hf_accy = highPass(input.lin_acc_y, state_.hpf_accy_prev,
                                    state_.hpf_accy_out, params_.hpf_alpha);
            result.hf_wz = highPass(input.yaw, state_.hpf_wz_prev,
                                state_.hpf_wz_out, params_.hpf_alpha);
            result.lf_yaw_rate = lowPass(input.ang_y, state_.lpf_yaw_rate, params_.lpf_alpha);
            // result.lf_roll = lowPass(input.roll, state_.lpf_roll, params_.lpf_alpha);
            // result.lf_pitch = lowPass(input.pitch, state_.lpf_pitch, params_.lpf_alpha);
            // ==== 添加滞环滤波 ====
            result.lf_roll = updateFilter(hyst_filter_roll_, input.roll);
            result.lf_pitch = updateFilter(hyst_filter_pitch_, input.pitch);
            // result.lf_roll = 
            result.dt = dt;

            return result;

            }

        void applyYawMapping(double angular_velocity, double dt) {
            const double current_yaw = state_.rpy[2];
            const bool is_turning_right = angular_velocity >= 0;
            double dynamic_gain = 0.0;
            if (state_.mapping_is_new) {
                if(is_turning_right) {
                    state_.mapping_scope = params_.max_yaw - current_yaw;
                } else {
                    state_.mapping_scope = params_.max_yaw + current_yaw;
                }
                state_.mapping_is_new = false;
            }
            //dynamic gain计算,全行程衰减
            if(is_turning_right) {
                const double t = 1- (params_.max_yaw - current_yaw) / state_.mapping_scope;
                dynamic_gain = 1.0 - t*t*(6.0 - 8.0*t + 3.0*t*t);
            } else if (!is_turning_right) {
                const double t = 1 - (params_.max_yaw + current_yaw) / state_.mapping_scope;
                dynamic_gain = 1.0 - t*t*(6.0 - 8.0*t + 3.0*t*t);
            }
            // 应用映射
            dynamic_gain = params_.yaw_mapping_ratio * std::max(0.0, std::min(dynamic_gain, 1.0));;
            state_.rpy[2] += angular_velocity * dynamic_gain * dt;
            state_.rpy[2] = std::max(std::min(state_.rpy[2], params_.max_yaw), -params_.max_yaw);
            std_msgs::Float64 dynamic_gain_msg;
            dynamic_gain_msg.data = dynamic_gain;
            dynamic_gain_pub.publish(dynamic_gain_msg);
        }
       
        bool shouldReset(double yaw_rate) {
            // 如果yaw_rate的绝对值小于stop_threshold，则返回true，否则返回false
            return std::abs(yaw_rate) < params_.stop_threshold;
        }
        void handle_yawReset_QuinticPolynomial(double dt) {
            
            const double TARGET_YAW = 0.0; //reset target yaw
            double current_yaw = state_.rpy[2];
            double yaw_error = TARGET_YAW - current_yaw;
            double error_abs = std::abs(yaw_error);

            if(state_.reset_is_new) {
                state_.reset_initial_error = error_abs;
                state_.reset_start_time = ros::Time::now();
                state_.reset_is_new = false;
                // ROS_WARN("Starting S-curve reset | Initial error: %.3f deg", error_abs);
            }
            double elapsed_time = (ros::Time::now() - state_.reset_start_time).toSec();
            double total_time = params_.S_reset_totalT_coff * 3 * state_.reset_initial_error / (2 * params_.MAX_YAW_RESET_RATE);
            total_time = std::max(total_time, 1.5);

            double normalized_time = std::max(0.0, std::min(elapsed_time / total_time, 1.0));
            double progress = 10.0 * pow(normalized_time, 3) - 15.0 * pow(normalized_time, 4) + 6.0 * pow(normalized_time, 5);
            double velocity_derivative = 30.0 * pow(normalized_time, 2) * pow(1.0 - normalized_time, 2);

            double direction = (yaw_error >= 0) ? 1.0 : -1.0;
            double new_velocity = velocity_derivative * state_.reset_initial_error / total_time * direction;
            new_velocity = std::max(-params_.MAX_YAW_RESET_RATE, std::min(params_.MAX_YAW_RESET_RATE, new_velocity));
            
            state_.rpy[2] += new_velocity * dt;
            state_.yaw_velocity = new_velocity;

            if(normalized_time >= 1.0 || error_abs <= params_.reset_deadzone) {
                state_.rpy[2] = TARGET_YAW;
                state_.yaw_velocity = 0.0;
                state_.yaw_resetting = false;
                state_.reset_is_new = true;
                // ROS_WARN("QuinticPolynomial reset completed || Reset completed in deadzone");
            }

        }
        // yaw reset T_function
        void handle_yawReset_T_curve(double dt) {
            const double RESET_TARGET_YAW = 0.0; //reset target yaw
            const double current_yaw = state_.rpy[2];
            double yaw_error = RESET_TARGET_YAW - state_.rpy[2];
            double error_abs = std::abs(yaw_error);
            int direction = (yaw_error >= 0) ? 1 : -1;

            if (state_.reset_is_new) {
                state_.reset_initial_error = error_abs;
                state_.reset_start_time = ros::Time::now();
                state_.yaw_decelerating = false;
                state_.reset_is_new = false;
                //
                const double V_max = params_.MAX_YAW_RESET_RATE;
                const double A_acc = params_.reset_acceleration;
                const double A_dec = params_.reset_deceleration;
                state_.critical_error = (V_max * V_max) / (2 * A_acc) + (V_max*V_max) / (2 * A_dec);
                if(state_.reset_initial_error > state_.critical_error) {
                    state_.deceleration_start_error = state_.critical_error - (V_max*V_max)/(2*A_dec);
                } else {
                    state_.deceleration_start_error = (A_dec / (A_dec + A_acc)) * state_.reset_initial_error;
                }
            }
            // deadzone reset and stop
            if(error_abs <= params_.reset_deadzone) {
                state_.yaw_velocity = 0.0;
                state_.yaw_decelerating = false;
                state_.rpy[2] = RESET_TARGET_YAW;
                state_.reset_is_new = true;
                return;
            } 
            // direction
            bool should_decelerate = error_abs <= state_.deceleration_start_error;;
            if(should_decelerate != state_.yaw_decelerating) {
                state_.yaw_decelerating = should_decelerate;
                // ROS_WARN("%s deceleration zone (error: %.3f)",
                //     should_decelerate ? "Entered" : "Exited", error_abs);
                if(state_.yaw_velocity * direction < 0.0) {
                    state_.yaw_velocity = 0;
                    // ROS_ERROR("Abnormal yaw velocity detected, setting to 0");
                }
            }
            double acceleration = 0.0;
            if(state_.yaw_decelerating) {
                acceleration = -params_.reset_deceleration * direction;
                if(state_.yaw_velocity * direction < -params_.MAX_YAW_RESET_RATE*0.1) {
                    acceleration = 0.0;
                    state_.yaw_velocity = 0;
                }
            } else {
                acceleration = params_.reset_acceleration * direction;
            }
            
            state_.yaw_velocity += acceleration * dt;
            state_.yaw_velocity = std::min(std::max(state_.yaw_velocity, -params_.MAX_YAW_RESET_RATE), params_.MAX_YAW_RESET_RATE);
            double delta_yaw = state_.yaw_velocity * dt;
            if (std::abs(delta_yaw) >= error_abs) {
                state_.rpy[2] = RESET_TARGET_YAW;
                state_.yaw_velocity = 0;
            } else {
                state_.rpy[2] += delta_yaw;
            }
            state_.rpy[2] = std::max(-params_.max_yaw, std::min(params_.max_yaw, state_.rpy[2]));
            
        }

        void handle_yawReset_S_curve(double dt) {
            const double TARGET_YAW = 0.0;
            constexpr double PHASE_RATIOS[] = {0.1, 0.2, 0.1, 0.2, 0.1, 0.1, 0.2}; // 7阶段时间比例 
        
            // 获取当前状态和方向 
            double current_yaw = state_.rpy[2];
            double yaw_error = TARGET_YAW - current_yaw;
            double error_abs = std::abs(yaw_error);
            const int direction = (yaw_error >= 0) ? 1 : -1; // 固定方向 
        
            // 初始化阶段 
            if (state_.reset_is_new) {
                state_.reset_initial_error = error_abs;
                state_.reset_start_time = ros::Time::now();
                state_.reset_is_new = false;
                state_.reset_phase = 0;
                state_.S_reset_accel = 0.0;
                state_.yaw_velocity = 0.0;
            }
        
            // 计算总时间和各阶段时间 
            double total_time = std::max(
                params_.S_reset_totalT_coff * 3 * state_.reset_initial_error / (2 * params_.MAX_YAW_RESET_RATE), 1.5 
            );
        
            // 确定当前阶段 
            double elapsed_time = (ros::Time::now() - state_.reset_start_time).toSec();
            int phase = 0;
            double accumulated_time = 0.0;
            for (int i = 0; i < 7; ++i) {
                accumulated_time += total_time * PHASE_RATIOS[i];
                if (elapsed_time < accumulated_time) {
                    phase = i;
                    break;
                }
            }
        
            // 计算加速度（考虑方向）
            double new_accel = state_.S_reset_accel;
            switch (phase) {
                case 0:  new_accel += params_.MAX_JERK * dt * direction; break; // 加加速 
                case 1:  break; // 匀加速 
                case 2:  new_accel -= params_.MAX_JERK * dt * direction; break; // 减加速 
                case 3:  new_accel = 0.0; break; // 匀速 
                case 4:  new_accel -= params_.MAX_JERK * dt * direction; break; // 加减速 
                case 5:  break; // 匀减速 
                case 6:  new_accel += params_.MAX_JERK * dt * direction; break; // 减减速 
            }
        
            // 应用物理限制 
            new_accel = std::min(std::max(new_accel, 
                                -params_.MAX_YAW_RESET_ACCEL), 
                                params_.MAX_YAW_RESET_ACCEL);
        
            // 计算速度（不再额外乘direction）
            double new_velocity = state_.yaw_velocity + new_accel * dt;
            new_velocity = std::min(std::max(new_velocity,
                                    -params_.MAX_YAW_RESET_RATE),
                                    params_.MAX_YAW_RESET_RATE);
        
            // 更新状态 
            state_.rpy[2] += new_velocity * dt;
            state_.yaw_velocity = new_velocity;
            state_.S_reset_accel = new_accel;
            state_.reset_phase = phase;
        
            // 终止条件 
            if (elapsed_time >= total_time || error_abs <= params_.reset_deadzone) {
                state_.rpy[2] = TARGET_YAW;
                state_.yaw_velocity = 0.0;
                state_.yaw_resetting = false;
                state_.reset_is_new = true;
            }
        }
    };


class ImuProcessor
{
private:
    ros::NodeHandle nh_;
    ros::Subscriber imu_sub_;
    ros::Subscriber fun_id_sub_;
    ros::Publisher state_pub_;
    ros::Publisher origin_imu_pub_;

    ros::Timer timer_;

    base_imu_transfer_mode1::platform_state cached_output_;
    base_imu_transfer_mode1::imu_syd imu_cached_;
    bool data_ready_ = false;
    std::mutex data_mutex_;
    int mode_id_;
    std::unique_ptr<WashoutFilter> washout_; // only used when mode_id_ == 1

public:
  ImuProcessor() 
        : nh_("~")
    {
        int mode_id = 0;
        nh_.param<int>("mode_id_", mode_id, 0);
        mode_id_ = mode_id;
        if(mode_id_ == 1) {
            washout_ = std::make_unique<WashoutFilter>(nh_);
        }

        imu_sub_ = nh_.subscribe("/imu_topic_vehicle", 10, &ImuProcessor::imuCallback, this);
        fun_id_sub_ = nh_.subscribe<std_msgs::Int8>("/codeState", 1, &ImuProcessor::funIdCallback, this);
        state_pub_ = nh_.advertise<base_imu_transfer_mode1::platform_state>("/platformState", 1);
        origin_imu_pub_ = nh_.advertise<base_imu_transfer_mode1::platform_state>("/origin_imu", 1);
        timer_ = nh_.createTimer(ros::Duration(0.02), &ImuProcessor::timerCallback, this);
    }
/*  */
private:
    void imuCallback(const base_imu_transfer_mode1::imu_syd::ConstPtr &msg)
    {
        if (std::isnan(msg->roll)) {
                    ROS_ERROR("Invalid roll value received!");
                    return;
                }
        std::lock_guard<std::mutex> lock(data_mutex_);
        imu_cached_ = *msg;
        if (msg->pitch > 0.0){
            imu_cached_.roll = 180.0 - msg->pitch;
        } else {
            imu_cached_.roll = -(msg->pitch + 180.0);
        }
        imu_cached_.pitch = msg->roll; // flip pitch and roll
        data_ready_ = true;
    }

    void funIdCallback(const std_msgs::Int8::ConstPtr &msg)
    {
        std::lock_guard<std::mutex> lock(washout_->mutex_);
        washout_->state_.current_fun_id = static_cast<int>(msg->data);
        washout_->state_.fun_id_time = ros::Time::now();
    }

    void timerCallback(const ros::TimerEvent& )
    {
        base_imu_transfer_mode1::platform_state output;
        base_imu_transfer_mode1::platform_state origin_imu_output;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if(!data_ready_) {
                ROS_WARN_THROTTLE(5, "waiting for first IMU output");
                return;
            }
            output.header.stamp = ros::Time::now();
            output.mode_id = mode_id_;
            if (mode_id_ == 1) {
                washout_->process(imu_cached_, output);
                origin_imu_output.header.stamp = ros::Time::now();
                origin_imu_output.pos_x = 0.0;
                origin_imu_output.pos_y = 0.0;
                origin_imu_output.pos_z = 0.0;
                origin_imu_output.pos_roll = imu_cached_.roll;
                origin_imu_output.pos_pitch = imu_cached_.pitch;
                origin_imu_output.pos_yaw = imu_cached_.yaw;
                origin_imu_output.acc_x = imu_cached_.lin_acc_x;
                origin_imu_output.acc_y = imu_cached_.lin_acc_y;
                origin_imu_output.acc_z = imu_cached_.lin_acc_z;
                origin_imu_pub_.publish(origin_imu_output);
            } else {
                output.pos_x = 0.0;
                output.pos_y = 0.0;
                output.pos_z = 0.0;
                output.pos_roll = imu_cached_.roll;
                output.pos_pitch = imu_cached_.pitch;
                output.pos_yaw = imu_cached_.yaw;
                output.acc_x = imu_cached_.lin_acc_x;
                output.acc_y = imu_cached_.lin_acc_y;
                output.acc_z = imu_cached_.lin_acc_z;
            }
            // 填充原始IMU角度信息的消息
        
        }
        state_pub_.publish(output);
        
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "base_imu_transfer_mode1");

    ImuProcessor processor;

    ros::spin();
    return 0;
}
