#include "CO_402.h"
#include "synhal.h"

void State402::update(uint16_t controlword, uint8_t mode)
{
    if (controlword != _controlword)
    {
        _controlword = controlword;
        switch (_state)
        {
        case InternalState::Not_Ready_To_Switch_On:
            on_not_ready_to_switch_on();
            break;
        case InternalState::Switch_On_Disabled:
            on_switch_on_disabled();
            break;
        case InternalState::Ready_To_Switch_On:
            on_ready_to_switch_on();
            break;
        case InternalState::Switched_On:
            on_switched_on();
            break;
        case InternalState::Operation_Enable:
            on_operation_enabled();
            break;
        case InternalState::Quick_Stop_Active:
            on_quickstop_active();
            break;
        case InternalState::Fault_Reaction_Active:
            break;
        case InternalState::Fault:
            // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Fault");
            break;
        default:
            break;
        }
    }
    if(mode != *_pmode)
    {
        *_pmode = mode;
    }
}

void State402::set_clr_status_bit(int bitset, int bitclr)
{
    syn::Atomic a;
    uint16_t state = *_pstatusword;
    state |= bitset;
    state &= ~bitclr;
    *_pstatusword = state;
}

void State402::on_not_ready_to_switch_on() { set_switch_on_disabled(); }

void State402::on_switch_on_disabled()
{
    if (is_shutdown())
    {
        set_ready_to_switch_on();
    }
}

void State402::on_ready_to_switch_on()
{
    if (is_disable_voltage())
    {
        set_switch_on_disabled();
    }
    if (is_switch_on())
    {
        set_switch_on();
    }
    if (is_faul_reset())
    {
        set_ready_to_switch_on();
    }
}

void State402::on_switched_on()
{
    if (is_disable_voltage())
    {
        set_switch_on_disabled();
    }
    if (is_shutdown())
    {
        set_ready_to_switch_on();
    }
    if (is_enable_operation())
    {
        set_operation_enabled();
    }
}

void State402::on_operation_enabled()
{
    if (is_disable_voltage())
    {
        set_switch_on_disabled();
    }
    if (is_shutdown())
    {
        set_ready_to_switch_on();
    }
    if (is_switch_on())
    {
        set_switch_on();
    }
    if (is_quickstop())
    {
        set_quick_stop();
    }
    {
        // std::scoped_lock<std::mutex> lock(w_mutex);
        is_relative = (((_controlword >> 6) & 1U) == 1U);
        is_halt = (((_controlword >> 8) & 1U) == 1U);
        is_new_setpoint = (((_controlword >> 4) & 1U) == 1U);
    }

    if (*_pmode != _mode)
    {
        // run mode changed, stop previous executer
        //   if (profiled_position_mode.joinable())
        //   {
        //     RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined profiled_position_mode thread.");
        //     profiled_position_mode.join();
        //   }
        //   if (cyclic_position_mode.joinable())
        //   {
        //     RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined cyclic_position_mode thread.");
        //     cyclic_position_mode.join();
        //   }
        //   if (interpolated_position_mode.joinable())
        //   {
        //     RCLCPP_INFO(
        //       rclcpp::get_logger("cia402_slave"), "Joined interpolated_position_mode thread.");
        //     interpolated_position_mode.join();
        //   }
        // store the new mode as the current mode
        _mode = (OperationMode)*_pmode;
        // and start the new running mode, if any
        switch (_mode)
        {
        case Cyclic_Synchronous_Position:
            // start_sync_pos_mode();
            break;
        case Profiled_Position:
            // start_profile_pos_mode();
            break;
        case Interpolated_Position:
            // start_interpolated_pos_mode();
            break;
        default:
            break;
        }
    }
}

void State402::on_quickstop_active()
{
    if (is_enable_operation())
    {
        set_operation_enabled();
    }
    if (is_disable_voltage())
    {
        set_switch_on_disabled();
    }
}

void State402::set_switch_on_disabled()
{
    // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Switch_On_Disabled");
    _state = InternalState::Switch_On_Disabled;
    set_clr_status_bit(SW_Switch_on_disabled,
                       SW_Ready_To_Switch_On | SW_Switched_On | SW_Operation_enabled | SW_Fault);
}

void State402::set_ready_to_switch_on()
{
    // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Ready_To_Switch_On");
    _state = InternalState::Ready_To_Switch_On;
    set_clr_status_bit(SW_Ready_To_Switch_On | SW_Quick_stop,
                       SW_Switched_On | SW_Operation_enabled | SW_Fault | SW_Switch_on_disabled);
}

void State402::set_switch_on()
{
    // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Switched_On");
    _state = InternalState::Switched_On;
    set_clr_status_bit(SW_Ready_To_Switch_On | SW_Switched_On | SW_Quick_stop,
                       SW_Operation_enabled | SW_Fault | SW_Switch_on_disabled);
}

void State402::set_operation_enabled()
{
    // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Operation_Enable");
    _state = InternalState::Operation_Enable;
    set_clr_status_bit(SW_Ready_To_Switch_On | SW_Switched_On | SW_Operation_enabled,
                       SW_Quick_stop | SW_Switch_on_disabled | SW_Fault);
}

void State402::set_quick_stop()
{
    // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Quick_Stop_Active");
    _state = InternalState::Quick_Stop_Active;
    set_clr_status_bit(SW_Ready_To_Switch_On | SW_Switched_On | SW_Operation_enabled,
                       SW_Quick_stop | SW_Switch_on_disabled | SW_Fault);
}

bool State402::is_shutdown()
{
    // std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((_controlword >> CW_Fault_Reset) & 1U) == 0U;
    bool qs_set = ((_controlword >> CW_Quick_Stop) & 1U) == 1U;
    bool ev_set = ((_controlword >> CW_Enable_Voltage) & 1U) == 1U;
    bool so_unset = ((_controlword >> CW_Switch_On) & 1U) == 0U;

    if (fr_unset && qs_set && ev_set && so_unset)
    {
        // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Shutdown.");
        return true;
    }
    return false;
}

bool State402::is_disable_voltage()
{
    // std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((_controlword >> CW_Fault_Reset) & 1U) == 0U;
    bool ev_unset = ((_controlword >> CW_Enable_Voltage) & 1U) == 0U;

    if (fr_unset && ev_unset)
    {
        // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Disable Voltage.");
        return true;
    }
    return false;
}

bool State402::is_switch_on()
{
    // std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((_controlword >> CW_Fault_Reset) & 1U) == 0U;
    bool eo_unset = ((_controlword >> CW_Enable_Operation) & 1U) == 0U;
    bool qs_set = ((_controlword >> CW_Quick_Stop) & 1U) == 1U;
    bool ev_set = ((_controlword >> CW_Enable_Voltage) & 1U) == 1U;
    bool so_set = ((_controlword >> CW_Switch_On) & 1U) == 1U;
    if (fr_unset && eo_unset && qs_set && ev_set && so_set)
    {
        // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Switch On.");
        return true;
    }
    return false;
}

bool State402::is_enable_operation()
{
    // std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((_controlword >> CW_Fault_Reset) & 1U) == 0U;
    bool eo_set = ((_controlword >> CW_Enable_Operation) & 1U) == 1U;
    bool qs_set = ((_controlword >> CW_Quick_Stop) & 1U) == 1U;
    bool ev_set = ((_controlword >> CW_Enable_Voltage) & 1U) == 1U;
    bool so_set = ((_controlword >> CW_Switch_On) & 1U) == 1U;
    if (fr_unset && eo_set && qs_set && ev_set && so_set)
    {
        // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Enable Operation.");
        return true;
    }
    return false;
}

bool State402::is_quickstop()
{
    // std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((_controlword >> CW_Fault_Reset) & 1U) == 0U;
    bool qs_unset = ((_controlword >> CW_Quick_Stop) & 1U) == 0U;
    bool ev_set = ((_controlword >> CW_Enable_Voltage) & 1U) == 1U;
    if (fr_unset && qs_unset && ev_set)
    {
        // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Quick Stop.");
        return true;
    }
    return false;
}

bool State402::is_faul_reset()
{
    // std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_set = ((_controlword >> CW_Fault_Reset) & 1U) == 1U;
    if (fr_set)
    {
        // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Fault Reset.");
        return true;
    }
    return false;
}

void State402::setStatusword(InternalState is)
{
    static const uint16_t r = SW_Ready_To_Switch_On;
    static const uint16_t s = SW_Switched_On;
    static const uint16_t o = SW_Operation_enabled;
    static const uint16_t f = SW_Fault;
    static const uint16_t q = SW_Quick_stop;
    static const uint16_t d = SW_Switch_on_disabled;

    if (is == _state)
    {
        return;
    }
    uint16_t *_pstatusword = 0;

    switch (is)
    {
    case Not_Ready_To_Switch_On:
        *_pstatusword = q;
        break;
    case Switch_On_Disabled:
        *_pstatusword = (d | q | 0 | 0 | 0 | 0);
        break;
    case Ready_To_Switch_On:
        *_pstatusword = (0 | q | 0 | 0 | 0 | r);
        break;
    case Switched_On:
        *_pstatusword = (0 | q | 0 | 0 | s | r);
        break;
    case Operation_Enable:
        *_pstatusword = (0 | q | 0 | o | s | r);
        break;
    case Quick_Stop_Active:
        *_pstatusword = (0 | 0 | 0 | o | s | r);
        break;
    case Fault_Reaction_Active:
        *_pstatusword = (0 | q | f | o | s | r);
        break;
    case Fault:
        *_pstatusword = (0 | q | f | 0 | 0 | 0);
        break;
    default:
        /// @todo Throw error here.
        break;
    }
}