#include "sub_entities.h"
#include "jalouzee_blinds.h"

namespace esphome {
namespace jalouzee_blinds {

void CalibrationButton::press_action() { this->parent_->on_calibration_button_pressed(); }
void CancelCalibrationButton::press_action() { this->parent_->on_cancel_calibration_button_pressed(); }
void FaultResetButton::press_action() { this->parent_->on_fault_reset_button_pressed(); }
void AngleSourceSelect::control(const std::string &value) { this->parent_->on_angle_source_select_changed(value); }
void FaultTimeoutNumber::control(float value) { this->parent_->on_fault_timeout_changed(value); }

}  // namespace jalouzee_blinds
}  // namespace esphome
