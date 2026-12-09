#include <ah_pid_esp.h>

// エンコーダー角度で台形プロファイル付き位置制御を1周期計算し、PWMを返す
static int run_pid_pos(float target, struct pos_pid_controller *pid_pos, struct encoder *enc,
                       struct feedforward *ff) {
  update_enc(enc);

  unsigned int now_time = millis();
  float dt = (now_time - pid_pos->pre_time) / 1000.00;
  if (pid_pos->pre_time == 0 || dt == 0) {
    dt = 0.01;
    pid_pos->current_smooth_target = enc->pos;
  }

  int pid_pos_value = calc_pos_control(target, enc->pos, dt, pid_pos, ff);

  pid_pos->pre_time = now_time;
  return pid_pos_value;
}

// ポテンショメーター角度で台形プロファイル付き位置制御を1周期計算し、PWMを返す
static int run_pid_pos_with_potentio(float target, float pot_angle, struct pos_pid_controller *pid_pos,
                                     struct encoder *enc, struct feedforward *ff) {
  enc->pos = pot_angle;

  unsigned int now_time = millis();
  float dt = (now_time - pid_pos->pre_time) / 1000.00;

  if (pid_pos->pre_time == 0 || dt == 0) {
    dt = 0.01;
    pid_pos->current_smooth_target = enc->pos;
  }
  int pid_pos_value = calc_pos_control(target, enc->pos, dt, pid_pos, ff);

  pid_pos->pre_time = now_time;
  return pid_pos_value;
}

// エンコーダー速度で速度型PIDを1周期計算し、PWMを返す
static int run_pid_vel(float target, struct vel_pid_controller *pid_vel, struct encoder *enc,
                       struct feedforward *ff) {
  unsigned int now_time = millis();
  float dt = (now_time - pid_vel->pre_time) / 1000.00;

  if (pid_vel->pre_time == 0 || dt == 0) {
    dt = 0.01;
  }

  update_enc(enc);
  int pid_vel_value = calc_vel_control(target, enc->vel, dt, pid_vel, ff);

  pid_vel->pre_time = now_time;
  return pid_vel_value;
}

// 位置PIDの出力を速度PIDの目標にするカスケード制御を1周期実行する(未使用)
static float run_pid_cascade_pos(float target, int motor_id,
                                 struct vel_pid_controller *pid_vel,
                                 struct pos_pid_controller *pid_pos,
                                 struct encoder *enc,
                                 struct motor_driver *driver) {
  unsigned int now_time = millis();
  float dt = (now_time - pid_vel->pre_time) / 1000.00;

  if (pid_vel->pre_time == 0 || dt == 0) {
    dt = 0.01;
  }

  update_enc(enc);
  int pid_pos_value = calc_pos_pid(target, enc->pos, dt, pid_pos);
  int pid_vel_value = calc_vel_pid(pid_pos_value, enc->vel, dt, pid_vel);

  write_to_motor(pid_vel_value, driver);

  pid_vel->pre_time = now_time;
  return pid_vel_value;
}

// ミューテックスを取って動作モードを書き込む
void set_mode(uint8_t operating_mode, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->operating_mode = operating_mode;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って目標位置を書き込む
void set_pos(float goal_pos, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->goal_pos = goal_pos;
    ctrl->goal_pos_set = 1;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って目標速度を書き込む
void set_vel(float goal_vel, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->goal_vel = goal_vel;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って目標PWMを書き込む
void set_pwm(int32_t goal_pwm, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->goal_pwm = goal_pwm;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取ってエア出力値を書き込む
void set_air(uint8_t air_val, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->air_val = air_val;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って位置PIDのPゲインを書き込む
void set_pos_p_gain(float pos_p_gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->POS_PID.kp = pos_p_gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って位置PIDのIゲインを書き込む
void set_pos_i_gain(float pos_i_gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->POS_PID.ki = pos_i_gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って位置PIDのDゲインを書き込む
void set_pos_d_gain(float pos_d_gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->POS_PID.kd = pos_d_gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って速度PIDのPゲインを書き込む
void set_vel_p_gain(float vel_p_gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->VEL_PID.kp = vel_p_gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って速度PIDのIゲインを書き込む
void set_vel_i_gain(float vel_i_gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->VEL_PID.ki = vel_i_gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って速度PIDのDゲインを書き込む
void set_vel_d_gain(float vel_d_gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->VEL_PID.kd = vel_d_gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取ってモーターの回転方向設定を書き込む
void set_motor_rot_dir(uint8_t motor_rot_dir, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->DRIVER.motor_rot_dir = motor_rot_dir;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取ってプロファイルの最大速度を書き込む
void set_profile_vel(float profile_vel, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->POS_PID.max_vel = profile_vel;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取ってプロファイルの最大加速度を書き込む
void set_profile_accel(float profile_accel, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->POS_PID.max_acc = profile_accel;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って速度の前送り係数[PWM/rps]を書き込む
void set_ff_vel_gain(float gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->FF.vel_gain = gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って加速度の前送り係数[PWM/(rps/s)]を書き込む
void set_ff_acc_gain(float gain, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->FF.acc_gain = gain;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って、ポテンショの範囲制限の最小角度[deg]を書き込む
void set_pot_limit_min(float angle, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->pot_limit_min = angle;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って、ポテンショの範囲制限の最大角度[deg]を書き込む
void set_pot_limit_max(float angle, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->pot_limit_max = angle;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って、エンコーダーの範囲制限の最小角度[deg]を書き込む(停止で0点が変わるため、停止すると解除される)
void set_enc_limit_min(float angle, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->enc_limit_min = angle;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って、エンコーダーの範囲制限の最大角度[deg]を書き込む(停止で0点が変わるため、停止すると解除される)
void set_enc_limit_max(float angle, struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->enc_limit_max = angle;
    xSemaphoreGive(ctrl->mutex);
  }
}

// ミューテックスを取って、最後に読んだポテンショの角度を読み出す
float get_current_pot(struct motor_controller *ctrl) {
  float angle = 0;
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    angle = ctrl->pot_angle;
    xSemaphoreGive(ctrl->mutex);
  }
  return angle;
}

// ミューテックスを取ってエンコーダーの現在角度を読み出す
float get_current_pos(struct motor_controller *ctrl) {
  float current_pos = 0;
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    current_pos = ctrl->ENC.pos;
    xSemaphoreGive(ctrl->mutex);
  }
  return current_pos;
}

// ミューテックスを取ってエンコーダーの現在速度を読み出す
float get_current_vel(struct motor_controller *ctrl) {
  float current_vel = 0;
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    current_vel = ctrl->ENC.vel;
    xSemaphoreGive(ctrl->mutex);
  }
  return current_vel;
}

// ポテンショの範囲制限が有効か(最大値が最小値より大きいか)を返す
static int pot_limit_enabled(struct motor_controller *ctrl) {
  return ctrl->pot_limit_max > ctrl->pot_limit_min;
}

// エンコーダーの範囲制限が有効か(最大値が最小値より大きいか)を返す
static int enc_limit_enabled(struct motor_controller *ctrl) {
  return ctrl->enc_limit_max > ctrl->enc_limit_min;
}

// 範囲制限が有効なときか、ポテンショ位置制御のときに、ポテンショの角度を読んで保存する
static void update_pot_angle(int operating_mode, struct motor_controller *ctrl) {
  if (ctrl->config.potentio < 0) {
    return;
  }
  if (pot_limit_enabled(ctrl) || operating_mode == potentio_position_mode) {
    ctrl->pot_angle = read_potentio(ctrl->config.potentio);
  }
}

// エア用のピンが、モーターのピンと別にあるか(またはCytronの方向ピンと共用か)を返す
static int air_available(struct motor_controller *ctrl) {
  struct motor_config *c = &ctrl->config;
  if (c->air < 0) {
    return 0;
  }
  if (c->driver == DRIVER_IBT2 && (c->air == c->pwm_a || c->air == c->pwm_b)) {
    return 0;
  }
  return c->air != c->pwm_a;
}

// 停止モード:出力0、エンコーダー・PID・前送りの状態と目標値を0に戻し、エンコーダーの範囲制限を解除する
static void run_stop(struct motor_controller *ctrl) {
  write_to_motor(0, &ctrl->DRIVER);
  reset_enc(&ctrl->ENC);
  ctrl->enc_limit_min = 0.00;
  ctrl->enc_limit_max = 0.00;
  reset_pos_pid(&ctrl->POS_PID);
  reset_vel_pid(&ctrl->VEL_PID);
  reset_feedforward(&ctrl->FF);
  ctrl->goal_pos = 0.00;
  ctrl->goal_vel = 0.00;
  ctrl->goal_pos_set = 0;
}

// ポテンショ位置制御で、PCから目標が来るまでは今の角度を目標にする(停止中に目標が0°になっているため)
static float potentio_goal(struct motor_controller *ctrl) {
  if (xSemaphoreTake(ctrl->mutex, portMAX_DELAY) == pdTRUE) {
    ctrl->goal_pos = hold_goal_until_set(ctrl->goal_pos, ctrl->pot_angle, &ctrl->goal_pos_set);
    xSemaphoreGive(ctrl->mutex);
  }
  return ctrl->goal_pos;
}

// 動作モードに応じたPWMを計算する(エア・停止・不明なモードは -1 を返して何もしない)
static int calc_mode_output(int operating_mode, struct motor_controller *ctrl, int *pwm) {
  if (operating_mode == encoder_position_mode) {
    float goal = ctrl->goal_pos;
    if (enc_limit_enabled(ctrl)) {
      goal = clamp_goal_to_range(goal, ctrl->enc_limit_min, ctrl->enc_limit_max);
    }
    *pwm = run_pid_pos(goal, &ctrl->POS_PID, &ctrl->ENC, &ctrl->FF);
  } else if (operating_mode == potentio_position_mode) {
    float goal = potentio_goal(ctrl);
    if (pot_limit_enabled(ctrl)) {
      goal = clamp_goal_to_range(goal, ctrl->pot_limit_min, ctrl->pot_limit_max);
    }
    *pwm = run_pid_pos_with_potentio(goal, ctrl->pot_angle, &ctrl->POS_PID, &ctrl->ENC, &ctrl->FF);
  } else if (operating_mode == velocity_mode) {
    *pwm = run_pid_vel(ctrl->goal_vel, &ctrl->VEL_PID, &ctrl->ENC, &ctrl->FF);
  } else if (operating_mode == pwm_mode) {
    update_enc(&ctrl->ENC);
    *pwm = ctrl->goal_pwm;
  } else {
    return -1;
  }
  return 0;
}

// 動作モードに応じて1周期分の処理を行い、範囲制限をかけてからモーターに出力する
static int run_pid_by_operating(int operating_mode,
                                struct motor_controller *ctrl) {
  update_pot_angle(operating_mode, ctrl);
  if (operating_mode == air_mode) {
    if (air_available(ctrl)) {
      digitalWrite(ctrl->config.air, ctrl->air_val);
    }
    return 0;
  }
  if (operating_mode == stop_mode) {
    run_stop(ctrl);
    return 0;
  }
  int pwm = 0;
  if (calc_mode_output(operating_mode, ctrl, &pwm) != 0) {
    return operating_mode;
  }
  if (pot_limit_enabled(ctrl)) {
    pwm = limit_output_by_range(pwm, ctrl->pot_angle, ctrl->pot_limit_min, ctrl->pot_limit_max);
  }
  if (enc_limit_enabled(ctrl)) {
    pwm = limit_output_by_range(pwm, ctrl->ENC.pos, ctrl->enc_limit_min, ctrl->enc_limit_max);
  }
  write_to_motor(pwm, &ctrl->DRIVER);
  return 0;
}

// 設定周期ごとに動作モードを読み、制御を実行するFreeRTOSタスク
static void run_pid(void *pvParameters) {
  float target = 0;
  int operating_mode = 0;
  motor_controller *ctrl = (motor_controller *)pvParameters;
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(ctrl->pid_period);

  while (1) {
    operating_mode = ctrl->operating_mode;
    run_pid_by_operating(operating_mode, ctrl);

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// 共有変数・PID・エンコーダー・ポテンショ・ドライバを初期化し、PIDタスクを起動する
void init_motor_controller(const int max_output_pwm, const int max_i_value,
                           const int enc_resolution,
                           const unsigned int pid_period, const int motor_id,
                           const struct motor_config *config,
                           struct motor_controller *ctrl) {
  ctrl->pid_period = pid_period;
  ctrl->motor_id = motor_id;
  ctrl->config = *config;
  ctrl->operating_mode = 0;
  ctrl->goal_pos = 0;
  ctrl->goal_vel = 0;
  ctrl->goal_pwm = 0;
  ctrl->current_pos = 0;
  ctrl->current_vel = 0;

  init_pos_pid(0, 0, 0, max_output_pwm, max_i_value, &ctrl->POS_PID);
  init_vel_pid(0, 0, 0, max_output_pwm, &ctrl->VEL_PID);
  init_feedforward(0, 0, &ctrl->FF);
  ctrl->pot_limit_min = 0;
  ctrl->pot_limit_max = 0;
  ctrl->pot_angle = 0;
  ctrl->enc_limit_min = 0;
  ctrl->enc_limit_max = 0;
  ctrl->goal_pos_set = 0;
  init_enc(motor_id, config->enc_a, config->enc_b, enc_resolution, &ctrl->ENC);
  if (config->potentio >= 0) {
    init_potentio(config->potentio);
  }
  init_motor(config->driver, config->pwm_a, config->pwm_b, motor_id, &ctrl->DRIVER);
  if (air_available(ctrl)) {
    pinMode(config->air, OUTPUT);
  }

  ctrl->mutex = xSemaphoreCreateMutex();

  xTaskCreate(run_pid,
              "pid",
              4096,
              (void *)ctrl,
              5,
              NULL
  );
}
