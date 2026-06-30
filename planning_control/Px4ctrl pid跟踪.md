# Px4ctrl pid跟踪

```c++
/**
 * PX4 B样条轨迹跟踪PID控制器
 * 功能：跟踪B样条轨迹，通过PID控制输出速度指令
 */

#pragma once

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>
#include <uORB/topics/trajectory_waypoint.h>
#include <uORB/topics/vehicle_status.h>

#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>
#include <lib/pid/pid.h>

#include <Eigen/Dense>
#include <vector>

using namespace matrix;
using namespace Eigen;

/**
 * B样条曲线类
 */
class BSpline {
public:
    BSpline() = default;
    
    /**
     * 初始化B样条曲线
     * @param control_points 控制点
     * @param degree 样条次数 (通常为3)
     * @param knot_vector 节点向量
     */
    bool initialize(const std::vector<Vector3f> &control_points, 
                   int degree, 
                   const std::vector<float> &knot_vector);
    
    /**
     * 计算B样条上的点
     * @param t 参数 [0, 1]
     * @return 3D位置点
     */
    Vector3f evaluate(float t) const;
    
    /**
     * 计算B样条的一阶导数 (速度)
     * @param t 参数 [0, 1]  
     * @return 3D速度向量
     */
    Vector3f derivative(float t) const;
    
    /**
     * 计算B样条的二阶导数 (加速度)
     * @param t 参数 [0, 1]
     * @return 3D加速度向量
     */
    Vector3f second_derivative(float t) const;

private:
    std::vector<Vector3f> _control_points;
    std::vector<float> _knot_vector;
    int _degree{3};
    
    /**
     * 计算B样条基函数
     */
    float basis_function(int i, int p, float t) const;
    
    /**
     * 计算B样条基函数导数
     */
    float basis_derivative(int i, int p, float t, int derivative_order) const;
};

/**
 * PID轨迹跟踪控制器
 */
class TrajectoryPIDController : public ModuleBase<TrajectoryPIDController>, 
                               public ModuleParams, 
                               public px4::ScheduledWorkItem 
{
public:
    TrajectoryPIDController();
    ~TrajectoryPIDController() override = default;

    /** @see ModuleBase */
    static int task_spawn(int argc, char *argv[]);
    static int custom_command(int argc, char *argv[]);
    static int print_usage(const char *reason = nullptr);

    void Run() override;

    bool init();

private:
    // uORB订阅
    uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
    uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
    
    // uORB发布
    uORB::Publication<vehicle_local_position_setpoint_s> _trajectory_setpoint_pub{ORB_ID(vehicle_local_position_setpoint)};
    
    // 当前状态
    vehicle_local_position_s _vehicle_local_position{};
    vehicle_status_s _vehicle_status{};
    
    // B样条轨迹
    BSpline _bspline_trajectory;
    bool _trajectory_loaded{false};
    
    // 轨迹参数
    float _trajectory_start_time{0.0f};
    float _trajectory_duration{10.0f}; // 轨迹总时长(秒)
    float _current_trajectory_time{0.0f};
    
    // PID控制器
    PID_t _pid_pos_x, _pid_pos_y, _pid_pos_z;
    PID_t _pid_vel_x, _pid_vel_y, _pid_vel_z;
    
    // 控制模式
    enum class ControlMode {
        POSITION_CONTROL,
        VELOCITY_CONTROL
    } _control_mode{ControlMode::VELOCITY_CONTROL};
    
    // 参数定义
    DEFINE_PARAMETERS(
        // 位置PID参数
        (ParamFloat<px4::params::TC_X_P>) _param_pos_p_x,
        (ParamFloat<px4::params::TC_X_I>) _param_pos_i_x, 
        (ParamFloat<px4::params::TC_X_D>) _param_pos_d_x,
        (ParamFloat<px4::params::TC_Y_P>) _param_pos_p_y,
        (ParamFloat<px4::params::TC_Y_I>) _param_pos_i_y,
        (ParamFloat<px4::params::TC_Y_D>) _param_pos_d_y,
        (ParamFloat<px4::params::TC_Z_P>) _param_pos_p_z,
        (ParamFloat<px4::params::TC_Z_I>) _param_pos_i_z,
        (ParamFloat<px4::params::TC_Z_D>) _param_pos_d_z,
        
        // 速度PID参数  
        (ParamFloat<px4::params::TC_VX_P>) _param_vel_p_x,
        (ParamFloat<px4::params::TC_VX_I>) _param_vel_i_x,
        (ParamFloat<px4::params::TC_VX_D>) _param_vel_d_x,
        (ParamFloat<px4::params::TC_VY_P>) _param_vel_p_y,
        (ParamFloat<px4::params::TC_VY_I>) _param_vel_i_y,
        (ParamFloat<px4::params::TC_VY_D>) _param_vel_d_y,
        (ParamFloat<px4::params::TC_VZ_P>) _param_vel_p_z,
        (ParamFloat<px4::params::TC_VZ_I>) _param_vel_i_z,
        (ParamFloat<px4::params::TC_VZ_D>) _param_vel_d_z,
        
        // 轨迹参数
        (ParamFloat<px4::params::TC_TRAJ_DUR>) _param_trajectory_duration
    )
    
    /**
     * 加载B样条轨迹
     */
    bool load_bspline_trajectory();
    
    /**
     * 更新PID参数
     */
    void update_pid_parameters();
    
    /**
     * 计算轨迹参考点
     * @param t 当前时间参数 [0, 1]
     * @param pos 输出位置
     * @param vel 输出速度  
     * @param acc 输出加速度
     */
    void compute_trajectory_reference(float t, Vector3f &pos, Vector3f &vel, Vector3f &acc);
    
    /**
     * 位置PID控制
     * @param pos_ref 参考位置
     * @param vel_ref 参考速度
     * @param pos_current 当前位置
     * @return 速度指令
     */
    Vector3f position_pid_control(const Vector3f &pos_ref, 
                                 const Vector3f &vel_ref,
                                 const Vector3f &pos_current);
    
    /**
     * 速度PID控制  
     * @param vel_ref 参考速度
     * @param vel_current 当前速度
     * @return 加速度指令
     */
    Vector3f velocity_pid_control(const Vector3f &vel_ref, 
                                 const Vector3f &vel_current);
    
    /**
     * 发布轨迹设定点
     */
    void publish_trajectory_setpoint(const Vector3f &pos_sp, 
                                   const Vector3f &vel_sp,
                                   const Vector3f &acc_sp,
                                   float yaw_sp);
    
    /**
     * 轨迹跟踪状态机
     */
    void trajectory_state_machine();
    
    /**
     * 安全检查
     */
    bool safety_check(const Vector3f &pos_sp, const Vector3f &vel_sp);
};

// ========== B样条实现 ==========

bool BSpline::initialize(const std::vector<Vector3f> &control_points, 
                        int degree, 
                        const std::vector<float> &knot_vector)
{
    if (control_points.size() < degree + 1) {
        PX4_ERR("Insufficient control points for B-spline degree %d", degree);
        return false;
    }
    
    if (knot_vector.size() != control_points.size() + degree + 1) {
        PX4_ERR("Invalid knot vector size");
        return false;
    }
    
    _control_points = control_points;
    _knot_vector = knot_vector;
    _degree = degree;
    
    return true;
}

Vector3f BSpline::evaluate(float t) const
{
    Vector3f point(0.0f, 0.0f, 0.0f);
    
    // 将t映射到节点向量范围
    float u = t * (_knot_vector[_knot_vector.size() - _degree - 1] - _knot_vector[_degree]) + _knot_vector[_degree];
    
    for (size_t i = 0; i < _control_points.size(); i++) {
        float basis = basis_function(i, _degree, u);
        point += _control_points[i] * basis;
    }
    
    return point;
}

Vector3f BSpline::derivative(float t) const  
{
    Vector3f velocity(0.0f, 0.0f, 0.0f);
    
    float u = t * (_knot_vector[_knot_vector.size() - _degree - 1] - _knot_vector[_degree]) + _knot_vector[_degree];
    float dt_du = _knot_vector[_knot_vector.size() - _degree - 1] - _knot_vector[_degree];
    
    for (size_t i = 0; i < _control_points.size(); i++) {
        float basis_deriv = basis_derivative(i, _degree, u, 1);
        velocity += _control_points[i] * basis_deriv * dt_du;
    }
    
    return velocity;
}

Vector3f BSpline::second_derivative(float t) const
{
    Vector3f acceleration(0.0f, 0.0f, 0.0f);
    
    float u = t * (_knot_vector[_knot_vector.size() - _degree - 1] - _knot_vector[_degree]) + _knot_vector[_degree];
    float dt_du = _knot_vector[_knot_vector.size() - _degree - 1] - _knot_vector[_degree];
    
    for (size_t i = 0; i < _control_points.size(); i++) {
        float basis_deriv2 = basis_derivative(i, _degree, u, 2);
        acceleration += _control_points[i] * basis_deriv2 * dt_du * dt_du;
    }
    
    return acceleration;
}

float BSpline::basis_function(int i, int p, float t) const
{
    if (p == 0) {
        return (_knot_vector[i] <= t && t < _knot_vector[i + 1]) ? 1.0f : 0.0f;
    }
    
    float left_coeff = 0.0f, right_coeff = 0.0f;
    
    if (_knot_vector[i + p] != _knot_vector[i]) {
        left_coeff = (t - _knot_vector[i]) / (_knot_vector[i + p] - _knot_vector[i]) * 
                     basis_function(i, p - 1, t);
    }
    
    if (_knot_vector[i + p + 1] != _knot_vector[i + 1]) {
        right_coeff = (_knot_vector[i + p + 1] - t) / (_knot_vector[i + p + 1] - _knot_vector[i + 1]) * 
                      basis_function(i + 1, p - 1, t);
    }
    
    return left_coeff + right_coeff;
}

// ========== 控制器实现 ==========

TrajectoryPIDController::TrajectoryPIDController() :
    ModuleParams(nullptr),
    ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
    // 初始化PID控制器
    pid_init(&_pid_pos_x, PID_MODE_DERIVATIV_CALC, 0.01f);
    pid_init(&_pid_pos_y, PID_MODE_DERIVATIV_CALC, 0.01f); 
    pid_init(&_pid_pos_z, PID_MODE_DERIVATIV_CALC, 0.01f);
    
    pid_init(&_pid_vel_x, PID_MODE_DERIVATIV_CALC, 0.01f);
    pid_init(&_pid_vel_y, PID_MODE_DERIVATIV_CALC, 0.01f);
    pid_init(&_pid_vel_z, PID_MODE_DERIVATIV_CALC, 0.01f);
}

bool TrajectoryPIDController::init()
{
    if (!load_bspline_trajectory()) {
        PX4_ERR("Failed to load B-spline trajectory");
        return false;
    }
    
    update_pid_parameters();
    
    ScheduleOnInterval(50_ms); // 20Hz控制频率
    
    return true;
}

void TrajectoryPIDController::Run()
{
    if (should_exit()) {
        ScheduleClear();
        return;
    }
    
    // 更新传感器数据
    _vehicle_local_position_sub.update(&_vehicle_local_position);
    _vehicle_status_sub.update(&_vehicle_status);
    
    // 更新参数
    update_pid_parameters();
    
    // 执行轨迹跟踪
    trajectory_state_machine();
}

bool TrajectoryPIDController::load_bspline_trajectory()
{
    // 示例：创建一个简单的圆形轨迹
    std::vector<Vector3f> control_points = {
        Vector3f(0.0f, 0.0f, -2.0f),      // 起点
        Vector3f(2.0f, 0.0f, -2.0f),      // 控制点1
        Vector3f(4.0f, 2.0f, -2.0f),      // 控制点2  
        Vector3f(2.0f, 4.0f, -2.0f),      // 控制点3
        Vector3f(0.0f, 4.0f, -2.0f),      // 控制点4
        Vector3f(-2.0f, 2.0f, -2.0f),     // 控制点5
        Vector3f(0.0f, 0.0f, -2.0f)       // 终点(回到起点)
    };
    
    // 均匀节点向量 (度数为3的B样条)
    std::vector<float> knot_vector = {0, 0, 0, 0, 1, 2, 3, 4, 4, 4, 4};
    
    return _bspline_trajectory.initialize(control_points, 3, knot_vector);
}

void TrajectoryPIDController::update_pid_parameters()
{
    // 更新位置PID参数
    pid_set_parameters(&_pid_pos_x, _param_pos_p_x.get(), _param_pos_i_x.get(), _param_pos_d_x.get(), 1.0f, 1.0f);
    pid_set_parameters(&_pid_pos_y, _param_pos_p_y.get(), _param_pos_i_y.get(), _param_pos_d_y.get(), 1.0f, 1.0f);
    pid_set_parameters(&_pid_pos_z, _param_pos_p_z.get(), _param_pos_i_z.get(), _param_pos_d_z.get(), 1.0f, 1.0f);
    
    // 更新速度PID参数
    pid_set_parameters(&_pid_vel_x, _param_vel_p_x.get(), _param_vel_i_x.get(), _param_vel_d_x.get(), 1.0f, 1.0f);
    pid_set_parameters(&_pid_vel_y, _param_vel_p_y.get(), _param_vel_i_y.get(), _param_vel_d_y.get(), 1.0f, 1.0f);
    pid_set_parameters(&_pid_vel_z, _param_vel_p_z.get(), _param_vel_i_z.get(), _param_vel_d_z.get(), 1.0f, 1.0f);
}

void TrajectoryPIDController::compute_trajectory_reference(float t, Vector3f &pos, Vector3f &vel, Vector3f &acc)
{
    // 确保t在[0,1]范围内
    t = math::constrain(t, 0.0f, 1.0f);
    
    pos = _bspline_trajectory.evaluate(t);
    vel = _bspline_trajectory.derivative(t);
    acc = _bspline_trajectory.second_derivative(t);
}

Vector3f TrajectoryPIDController::position_pid_control(const Vector3f &pos_ref, 
                                                     const Vector3f &vel_ref,
                                                     const Vector3f &pos_current)
{
    Vector3f pos_error = pos_ref - pos_current;
    
    float vel_cmd_x = pid_calculate(&_pid_pos_x, pos_error(0), 0.0f, 0.05f, 0.0f) + vel_ref(0);
    float vel_cmd_y = pid_calculate(&_pid_pos_y, pos_error(1), 0.0f, 0.05f, 0.0f) + vel_ref(1);  
    float vel_cmd_z = pid_calculate(&_pid_pos_z, pos_error(2), 0.0f, 0.05f, 0.0f) + vel_ref(2);
    
    return Vector3f(vel_cmd_x, vel_cmd_y, vel_cmd_z);
}

Vector3f TrajectoryPIDController::velocity_pid_control(const Vector3f &vel_ref, 
                                                     const Vector3f &vel_current)
{
    Vector3f vel_error = vel_ref - vel_current;
    
    float acc_cmd_x = pid_calculate(&_pid_vel_x, vel_error(0), 0.0f, 0.05f, 0.0f);
    float acc_cmd_y = pid_calculate(&_pid_vel_y, vel_error(1), 0.0f, 0.05f, 0.0f);
    float acc_cmd_z = pid_calculate(&_pid_vel_z, vel_error(2), 0.0f, 0.05f, 0.0f);
    
    return Vector3f(acc_cmd_x, acc_cmd_y, acc_cmd_z);
}

void TrajectoryPIDController::trajectory_state_machine()
{
    if (!_trajectory_loaded || _vehicle_status.arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
        return;
    }
    
    // 计算当前轨迹时间
    hrt_abstime current_time = hrt_absolute_time();
    
    if (_trajectory_start_time == 0.0f) {
        _trajectory_start_time = current_time / 1e6f; // 转换为秒
    }
    
    float elapsed_time = (current_time / 1e6f) - _trajectory_start_time;
    float t = math::constrain(elapsed_time / _trajectory_duration, 0.0f, 1.0f);
    
    // 计算轨迹参考
    Vector3f pos_ref, vel_ref, acc_ref;
    compute_trajectory_reference(t, pos_ref, vel_ref, acc_ref);
    
    // 当前状态
    Vector3f pos_current(_vehicle_local_position.x, _vehicle_local_position.y, _vehicle_local_position.z);
    Vector3f vel_current(_vehicle_local_position.vx, _vehicle_local_position.vy, _vehicle_local_position.vz);
    
    Vector3f vel_setpoint, acc_setpoint;
    
    if (_control_mode == ControlMode::POSITION_CONTROL) {
        // 位置控制模式：位置误差 → 速度指令
        vel_setpoint = position_pid_control(pos_ref, vel_ref, pos_current);
        acc_setpoint = acc_ref; // 前馈加速度
        
    } else {
        // 速度控制模式：直接输出速度指令
        vel_setpoint = vel_ref;
        acc_setpoint = velocity_pid_control(vel_ref, vel_current) + acc_ref;
    }
    
    // 安全检查
    if (safety_check(pos_ref, vel_setpoint)) {
        publish_trajectory_setpoint(pos_ref, vel_setpoint, acc_setpoint, 0.0f);
    }
    
    // 轨迹完成检查
    if (t >= 1.0f) {
        PX4_INFO("Trajectory tracking completed");
        _trajectory_start_time = 0.0f; // 重置，可重新开始
    }
}

void TrajectoryPIDController::publish_trajectory_setpoint(const Vector3f &pos_sp, 
                                                        const Vector3f &vel_sp,
                                                        const Vector3f &acc_sp,
                                                        float yaw_sp)
{
    vehicle_local_position_setpoint_s setpoint{};
    
    setpoint.timestamp = hrt_absolute_time();
    
    // 位置设定点
    setpoint.x = pos_sp(0);
    setpoint.y = pos_sp(1); 
    setpoint.z = pos_sp(2);
    
    // 速度设定点
    setpoint.vx = vel_sp(0);
    setpoint.vy = vel_sp(1);
    setpoint.vz = vel_sp(2);
    
    // 加速度设定点  
    setpoint.acceleration[0] = acc_sp(0);
    setpoint.acceleration[1] = acc_sp(1);
    setpoint.acceleration[2] = acc_sp(2);
    
    // 姿态设定点
    setpoint.yaw = yaw_sp;
    setpoint.yawspeed = 0.0f;
    
    _trajectory_setpoint_pub.publish(setpoint);
}

bool TrajectoryPIDController::safety_check(const Vector3f &pos_sp, const Vector3f &vel_sp)
{
    // 位置限制检查
    const float max_pos = 50.0f; // 最大位置范围
    if (pos_sp.norm() > max_pos) {
        PX4_WARN("Position setpoint exceeds safety limits");
        return false;
    }
    
    // 速度限制检查  
    const float max_vel = 10.0f; // 最大速度
    if (vel_sp.norm() > max_vel) {
        PX4_WARN("Velocity setpoint exceeds safety limits");
        return false;
    }
    
    return true;
}

// ========== 模块接口实现 ==========

int TrajectoryPIDController::task_spawn(int argc, char *argv[])
{
    TrajectoryPIDController *instance = new TrajectoryPIDController();
    
    if (instance) {
        _object.store(instance);
        _task_id = task_id_is_work_queue;
        
        if (instance->init()) {
            return PX4_OK;
        }
        
    } else {
        PX4_ERR("alloc failed");
    }
    
    delete instance;
    _object.store(nullptr);
    _task_id = -1;
    
    return PX4_ERROR;
}

int TrajectoryPIDController::custom_command(int argc, char *argv[])
{
    return print_usage("unknown command");
}

int TrajectoryPIDController::print_usage(const char *reason)
{
    if (reason) {
        PX4_WARN("%s\n", reason);
    }
    
    PRINT_MODULE_DESCRIPTION(
        R"DESCR_STR(
### Description
B-spline trajectory tracking controller using PID control.
Tracks smooth trajectories and publishes velocity commands.

)DESCR_STR");
    
    PRINT_MODULE_USAGE_NAME("trajectory_pid_controller", "controller");
    PRINT_MODULE_USAGE_COMMAND("start");
    PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
    
    return 0;
}

extern "C" __EXPORT int trajectory_pid_controller_main(int argc, char *argv[])
{
    return TrajectoryPIDController::main(argc, argv);
}
```

