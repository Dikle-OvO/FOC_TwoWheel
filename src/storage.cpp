#include "storage.h"
#include "app_state.h"
#include "config.h"
#include <Preferences.h>

namespace {
Preferences s_prefs;
}

void storageLoadParams() {
  s_prefs.begin(NVS_NAMESPACE, true);
  if (s_prefs.getUInt("magic", 0) == NVS_MAGIC) {
    ControlParams p = makeDefaultParams();
    p.kp_stb           = s_prefs.getFloat("kp_stb", p.kp_stb);
    p.kd_stb           = s_prefs.getFloat("kd_stb", p.kd_stb);
    p.ff_vel           = s_prefs.getFloat("ff_vel", p.ff_vel);
    p.kp_vel           = s_prefs.getFloat("kp_vel", p.kp_vel);
    p.ki_vel           = s_prefs.getFloat("ki_vel", p.ki_vel);
    p.kp_pos           = s_prefs.getFloat("kp_pos", p.kp_pos);
    p.pitch_offset     = s_prefs.getFloat("offset", p.pitch_offset);
    p.kp_turn          = s_prefs.getFloat("kp_turn", p.kp_turn);
    p.ff_turn          = s_prefs.getFloat("ff_turn", p.ff_turn);
    p.kd_yaw           = s_prefs.getFloat("kd_yaw", p.kd_yaw);
    p.steer_dir        = s_prefs.getFloat("steer_dir", p.steer_dir);
    p.max_vel          = s_prefs.getFloat("max_vel", p.max_vel);
    p.max_turn_vel     = s_prefs.getFloat("max_tvel", p.max_turn_vel);
    p.max_target_pitch = s_prefs.getFloat("max_tp", p.max_target_pitch);
    p.max_voltage      = s_prefs.getFloat("max_v", p.max_voltage);
    p.max_steer_v      = s_prefs.getFloat("max_sv", p.max_steer_v);
    p.imu_tau          = s_prefs.getFloat("imu_tau", p.imu_tau);
    p.lpf_gyro_tf      = s_prefs.getFloat("tf_gyro", p.lpf_gyro_tf);
    p.lpf_vel_tf       = s_prefs.getFloat("tf_vel", p.lpf_vel_tf);
    p.lpf_pitch_tf     = s_prefs.getFloat("tf_pit", p.lpf_pitch_tf);
    p.lpf_throt_tf     = s_prefs.getFloat("tf_thr", p.lpf_throt_tf);
    p.lpf_steer_tf     = s_prefs.getFloat("tf_str", p.lpf_steer_tf);
    p.fall_angle       = s_prefs.getFloat("fall_ang", p.fall_angle);
    stateSetParams(p, false);
    Serial.println("已从 Flash 加载调优参数");
  }
  s_prefs.end();
}

void storageSaveParams() {
  ControlParams p = stateGetParams();

  s_prefs.begin(NVS_NAMESPACE, false);
  s_prefs.putUInt("magic", NVS_MAGIC);
  s_prefs.putFloat("kp_stb", p.kp_stb);
  s_prefs.putFloat("kd_stb", p.kd_stb);
  s_prefs.putFloat("ff_vel", p.ff_vel);
  s_prefs.putFloat("kp_vel", p.kp_vel);
  s_prefs.putFloat("ki_vel", p.ki_vel);
  s_prefs.putFloat("kp_pos", p.kp_pos);
  s_prefs.putFloat("offset", p.pitch_offset);
  s_prefs.putFloat("kp_turn", p.kp_turn);
  s_prefs.putFloat("ff_turn", p.ff_turn);
  s_prefs.putFloat("kd_yaw", p.kd_yaw);
  s_prefs.putFloat("steer_dir", p.steer_dir);
  s_prefs.putFloat("max_vel", p.max_vel);
  s_prefs.putFloat("max_tvel", p.max_turn_vel);
  s_prefs.putFloat("max_tp", p.max_target_pitch);
  s_prefs.putFloat("max_v", p.max_voltage);
  s_prefs.putFloat("max_sv", p.max_steer_v);
  s_prefs.putFloat("imu_tau", p.imu_tau);
  s_prefs.putFloat("tf_gyro", p.lpf_gyro_tf);
  s_prefs.putFloat("tf_vel", p.lpf_vel_tf);
  s_prefs.putFloat("tf_pit", p.lpf_pitch_tf);
  s_prefs.putFloat("tf_thr", p.lpf_throt_tf);
  s_prefs.putFloat("tf_str", p.lpf_steer_tf);
  s_prefs.putFloat("fall_ang", p.fall_angle);
  s_prefs.end();
  Serial.println("已保存调优参数到 Flash");
}
