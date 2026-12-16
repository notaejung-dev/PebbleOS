/* SPDX-FileCopyrightText: 2026 notaejung-dev */
/* SPDX-License-Identifier: Apache-2.0 */

// 앱용 자이로 API의 앱 쪽. 앱 태스크에서 돌고, 커널과는 sys_gyro_manager_* 시스템 콜로만
// 이야기한다.

#include "gyro_service.h"


#include <applib/app_logging.h>
#include <applib/applib_malloc.auto.h>
#include <pebble/services/gyro_manager.h>
#include <process_state/app_state/app_state.h>

// 콜백 이벤트에 실어 보내는 표. 구독을 끊으면 state가 NULL이 된다
typedef struct GyroSubscriptionToken {
  GyroServiceState *state;
  // 앱 함수가 도는 중이면 true. 그동안 구독을 끊어도 표를 바로 해제하지 않는다
  bool running;
} GyroSubscriptionToken;

// 지금 태스크의 구독 상태. 앱 태스크만 지원한다
static GyroServiceState *prv_get_state(void) {
  if (pebble_task_get_current() != PebbleTask_App) {
    return nullptr;
  }
  return app_state_get_gyro_state();
}

// 커널 쪽 구독을 지우고 표를 정리한다
static void prv_drop_subscription(GyroServiceState *state) {
  if (state->manager_state == nullptr) {
    return;
  }
  bool outstanding = sys_gyro_manager_unsubscribe(state->manager_state);
  GyroSubscriptionToken *token = state->token;
  token->state = nullptr;
  // 큐에 남은 이벤트나 지금 도는 함수가 표를 쓰고 있으면 그쪽에서 해제한다
  if (!outstanding && !token->running) {
    applib_free(token);
  }
  state->manager_state = nullptr;
  state->token = nullptr;
}

// 샘플 묶음이 모였을 때 앱 태스크에서 불린다
static void prv_handle_data(void *context) {
  GyroSubscriptionToken *token = context;
  GyroServiceState *state = token->state;

  // 이벤트가 나간 뒤 구독이 끊겼으면 표만 해제한다
  if (state == nullptr) {
    applib_free(token);
    return;
  }

  // 샘플은 앱 스택에 받는다 (최대 25개 × 12바이트)
  GyroData data[GYRO_MAX_SAMPLES_PER_UPDATE];
  uint64_t timestamp_ms;
  uint32_t n = sys_gyro_manager_read(state->manager_state, data, state->samples_per_update,
                                     &timestamp_ms);
  if (n == 0U || state->handler == nullptr) {
    return;
  }

  token->running = true;
  state->handler(data, n, timestamp_ms);
  token->running = false;

  // 앱 함수 안에서 구독을 끊었으면 이제 표를 해제한다
  if (token->state == nullptr) {
    applib_free(token);
  }
}

// 상태를 비운다
void gyro_service_state_init(GyroServiceState *state) {
  *state = (GyroServiceState){
    .rate = GYRO_SAMPLING_25HZ,
    .samples_per_update = 1U,
  };
}

// 앱이 끝날 때: 커널 쪽 구독을 모두 지운다. 앱 메모리는 통째로 사라지므로 표는 따로 해제하지 않는다
void gyro_service_cleanup_task_session(PebbleTask task) {
  gyro_manager_remove_task_subscriptions(task);
}

// 구독 시작 (이미 구독 중이면 새 설정으로 바꾼다)
void gyro_data_service_subscribe(uint32_t samples_per_update, GyroDataHandler handler) {
  GyroServiceState *state = prv_get_state();
  if (state == nullptr) {
    APP_LOG(LOG_LEVEL_ERROR, "Gyro is only available to the foreground app");
    return;
  }

  if (samples_per_update == 0U) {
    samples_per_update = 1U;
  }
  if (samples_per_update > GYRO_MAX_SAMPLES_PER_UPDATE) {
    APP_LOG(LOG_LEVEL_WARNING, "%d gyro samples per update requested, max is %d",
            (int)samples_per_update, (int)GYRO_MAX_SAMPLES_PER_UPDATE);
    samples_per_update = GYRO_MAX_SAMPLES_PER_UPDATE;
  }

  GyroSubscriptionToken *token = applib_malloc(sizeof(GyroSubscriptionToken));
  if (token == nullptr) {
    APP_LOG(LOG_LEVEL_ERROR, "Not enough memory to subscribe to the gyro");
    return;
  }
  *token = (GyroSubscriptionToken){.state = state};

  // 새 구독을 먼저 만든 뒤 옛 구독을 지운다. 그래야 그사이에 자이로가 꺼졌다 켜지지 않는다
  GyroManagerState *manager_state =
      sys_gyro_manager_subscribe(state->rate, samples_per_update, prv_handle_data, token);
  if (manager_state == nullptr) {
    APP_LOG(LOG_LEVEL_ERROR, "This watch has no gyroscope, or it could not be started");
    applib_free(token);
    return;
  }

  prv_drop_subscription(state);
  state->manager_state = manager_state;
  state->token = token;
  state->handler = handler;
  state->samples_per_update = samples_per_update;
}

// 구독 끝
void gyro_data_service_unsubscribe(void) {
  GyroServiceState *state = prv_get_state();
  if (state == nullptr) {
    return;
  }
  prv_drop_subscription(state);
  state->handler = nullptr;
}

// 샘플링 주기 바꾸기
int gyro_service_set_sampling_rate(GyroSamplingRate rate) {
  GyroServiceState *state = prv_get_state();
  if (state == nullptr) {
    return -1;
  }
  if (rate != GYRO_SAMPLING_25HZ && rate != GYRO_SAMPLING_50HZ && rate != GYRO_SAMPLING_100HZ) {
    return -1;
  }
  if (state->manager_state != nullptr &&
      sys_gyro_manager_set_sampling_rate(state->manager_state, rate) != 0) {
    return -1;
  }
  state->rate = rate;
  return 0;
}

// 최근 샘플 읽기
int gyro_service_peek(GyroData *data) {
  if (data == nullptr) {
    return -1;
  }
  return (sys_gyro_manager_peek(data) == 0) ? 0 : -1;
}
