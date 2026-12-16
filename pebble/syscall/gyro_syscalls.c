/* SPDX-FileCopyrightText: 2026 notaejung-dev */
/* SPDX-License-Identifier: Apache-2.0 */

// 앱용 자이로 API의 커널 쪽. 구독자마다 sensing 클라이언트를 하나 만들고, 구독자가 없으면
// sensing이 자이로를 샘플링하지 않으므로 자이로는 꺼진 채로 있다.

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <pbl/kernel/syscall.h>

#include <kernel/events.h>
#include <kernel/pebble_tasks.h>
#include <pebble/services/gyro_manager.h>

#ifdef CONFIG_SENSOR_GYRO

#include <pbl/drivers/sensor.h>
#include <pbl/kernel/assert.h>
#include <pbl/kernel/malloc.h>
#include <pbl/kernel/msgq.h>
#include <pbl/kernel/time.h>
#include <pbl/kernel/work.h>
#include <pbl/logging/logging.h>
#include <pbl/sensing/sensing.h>
#include <pbl/util/list.h>
#include <pbl/util/math.h>

PBL_LOG_MODULE_DEFINE(service_gyro_manager, LOG_LEVEL_INFO);

// sensing에서 한 번에 읽는 프레임 수 (스택을 아끼려고 나눠 읽는다)
#define READ_CHUNK 8U

// sensing에서 rad/s의 백만분의 일(µrad/s) 단위로 받는다
#define SCALE_URAD 1000000U

// 구독자 하나의 커널 쪽 상태
struct GyroManagerState {
  // 구독자 목록에 매다는 고리. 맨 앞에 있어야 목록 노드를 상태로 바로 바꿀 수 있다
  ListNode list_node;
  // 이 구독자의 sensing 클라이언트
  struct pbl_sensing_client client;
  // 콜백을 보낼 태스크
  PebbleTask task;
  // 샘플이 모이면 부를 함수와 그 인자
  CallbackEventCallback data_cb;
  void *data_cb_context;
  // 콜백 한 번에 모일 샘플 수
  uint16_t samples_per_update;
  // 콜백 이벤트가 큐에 있거나 처리 중이면 true
  bool event_posted;
};

// 모든 구독자 목록
static ListNode *s_subscribers;

// 시계를 뒤집어 찼는지
static bool s_rotated;

// 지원하는 샘플링 주기인지 확인한다
static bool prv_is_supported_rate(GyroSamplingRate rate) {
  switch (rate) {
    case GYRO_SAMPLING_25HZ:
    case GYRO_SAMPLING_50HZ:
    case GYRO_SAMPLING_100HZ:
      return true;
    default:
      return false;
  }
}

// µrad/s를 앱 API 단위인 mdps(초당 밀리도)로 바꾼다. 1 rad = 180000/π mdps
static int32_t prv_mdps(int32_t urad_s) {
  int64_t n = (int64_t)urad_s * 180000;
  // 3141593 = π × 10^6, 반올림을 위해 절반을 더하거나 뺀다
  return (int32_t)((n + (n < 0 ? -1570796 : 1570796)) / 3141593);
}

// sensing 값 세 개를 앱 샘플 하나로 바꾼다. 뒤집어 찼으면 X, Y를 뒤집는다
static GyroData prv_make_sample(const int32_t urad_s[3]) {
  GyroData d = {
    .x = prv_mdps(urad_s[0]),
    .y = prv_mdps(urad_s[1]),
    .z = prv_mdps(urad_s[2]),
  };
  if (s_rotated) {
    d.x = -d.x;
    d.y = -d.y;
  }
  return d;
}

// 가동 시간(uptime)에서 벽시계 시각으로 바꾸는 차이, 밀리초
static int64_t prv_realtime_offset_ms(void) {
  return (int64_t)pbl_realtime_ms() - (int64_t)pbl_uptime_ms();
}

// 구독한 태스크로 콜백 이벤트를 보낸다. 큐가 꽉 차면 false
static bool prv_post_callback(GyroManagerState *state) {
  switch (state->task) {
    case PebbleTask_App:
    case PebbleTask_Worker:
    case PebbleTask_KernelMain: {
      PebbleEvent event = {
        .type = PEBBLE_CALLBACK_EVENT,
        .callback = {
          .callback = state->data_cb,
          .data = state->data_cb_context,
        },
      };
      return pbl_msgq_put(pebble_task_get_to_queue(state->task), &event, PBL_NO_WAIT) == 0;
    }
    default:
      return false;
  }
}

// sensing이 원한 수만큼 프레임이 모였다고 알려 줄 때 불린다 (시스템 작업 큐, 잠금 쥔 채)
static bool prv_notify(struct pbl_sensing_client *client) {
  GyroManagerState *state = client->user_data;

  state->event_posted = prv_post_callback(state);
  // false를 돌려주면 sensing이 다음 묶음 때 다시 알려 준다
  return state->event_posted;
}

// 다음 묶음을 기다리기 시작한다. 이벤트가 나가 있는 동안은 기다리지 않는다
static void prv_arm(GyroManagerState *state) {
  pbl_sensing_arm(&state->client, state->event_posted ? 0U : state->samples_per_update);
}

// 앱이 넘긴 핸들이 정말 우리가 준 것인지 목록에서 찾아본다. 잠금을 쥔 채 불러야 한다
static bool prv_is_valid_locked(const GyroManagerState *state) {
  for (ListNode *node = s_subscribers; node != nullptr; node = node->next) {
    if ((const GyroManagerState *)node == state) {
      return true;
    }
  }
  return false;
}

// 앱에서 온 호출이면 핸들이 이 태스크의 것인지 확인하고, 아니면 앱을 끝낸다
static void prv_check_from_user(const GyroManagerState *state, bool from_user) {
  if (!from_user) {
    return;
  }
  pbl_sensing_lock(ACCEL);
  bool valid = state != nullptr && prv_is_valid_locked(state) &&
               state->task == pebble_task_get_current();
  pbl_sensing_unlock(ACCEL);
  if (!valid) {
    PBL_LOG_ERR("Rejecting unknown GyroManagerState %p", state);
    pbl_syscall_fail();
  }
}

// 구독자 하나를 지운다. 잠금을 쥔 채 불러야 한다
static void prv_remove_locked(GyroManagerState *state) {
  pbl_sensing_client_remove(&state->client);
  list_remove(&state->list_node, &s_subscribers, nullptr);
  pbl_free(state);
}

// 구독 만들기
PBL_SYSCALL(GyroManagerState *, sys_gyro_manager_subscribe, (VAL, GyroSamplingRate, rate),
            (VAL, uint32_t, samples_per_update), (VAL, CallbackEventCallback, data_cb),
            (VAL, void *, context)) {
  // 앱에서 온 호출은 콜백이 그 앱의 태스크에서만 돌게 한다 (커널 권한으로 돌지 않게)
  PebbleTask task = pebble_task_get_current();
  if (task != PebbleTask_App && task != PebbleTask_Worker && task != PebbleTask_KernelMain) {
    return nullptr;
  }

  if (!prv_is_supported_rate(rate)) {
    rate = GYRO_SAMPLING_25HZ;
  }
  samples_per_update = PBL_CLAMP(samples_per_update, 1U, GYRO_MAX_SAMPLES_PER_UPDATE);

  GyroManagerState *state = pbl_malloc(sizeof(GyroManagerState));
  if (state == nullptr) {
    return nullptr;
  }

  pbl_sensing_lock(ACCEL);
  *state = (GyroManagerState){
    .client =
        {
          .sensor = ACCEL,
          .type = PBL_SENSOR_ANGL_VEL,
          .scale = SCALE_URAD,
          .frequency_mhz = (uint32_t)rate * 1000U,
          .batch = (uint16_t)samples_per_update,
          .notify = prv_notify,
          .user_data = state,
        },
    .task = task,
    .data_cb = data_cb,
    .data_cb_context = context,
    .samples_per_update = (uint16_t)samples_per_update,
  };

  // 이 클라이언트가 추가되는 순간부터 sensing이 자이로를 샘플링한다
  int ret = pbl_sensing_client_add(&state->client);
  if (ret != 0) {
    pbl_sensing_unlock(ACCEL);
    PBL_LOG_ERR("Could not add gyro sensing client (%d)", ret);
    pbl_free(state);
    return nullptr;
  }
  s_subscribers = list_insert_before(s_subscribers, &state->list_node);
  prv_arm(state);
  pbl_sensing_unlock(ACCEL);

  PBL_LOG_DBG("Gyro subscribed at %u Hz, %u per update", (unsigned)rate,
              (unsigned)samples_per_update);
  return state;
}

// 구독 지우기
PBL_SYSCALL(bool, sys_gyro_manager_unsubscribe, (VAL, GyroManagerState *, state)) {
  prv_check_from_user(state, from_user);

  pbl_sensing_lock(ACCEL);
  bool outstanding = state->event_posted;
  prv_remove_locked(state);
  pbl_sensing_unlock(ACCEL);

  return outstanding;
}

// 샘플링 주기 바꾸기
PBL_SYSCALL(int, sys_gyro_manager_set_sampling_rate, (VAL, GyroManagerState *, state),
            (VAL, GyroSamplingRate, rate)) {
  prv_check_from_user(state, from_user);
  if (!prv_is_supported_rate(rate)) {
    return -EINVAL;
  }

  pbl_sensing_lock(ACCEL);
  pbl_sensing_client_set_frequency(&state->client, (uint32_t)rate * 1000U);
  pbl_sensing_unlock(ACCEL);
  return 0;
}

// 모인 샘플 가져가기. 다 가져간 뒤 다음 묶음을 기다린다
PBL_SYSCALL(uint32_t, sys_gyro_manager_read, (VAL, GyroManagerState *, state),
            (OUT_ARRAY, GyroData *, data, max), (VAL, uint32_t, max),
            (OUT, uint64_t *, timestamp_ms)) {
  prv_check_from_user(state, from_user);

  uint32_t count = 0U;
  *timestamp_ms = 0U;

  pbl_sensing_lock(ACCEL);
  while (count < max) {
    int32_t urad_s[READ_CHUNK][3];
    uint64_t timestamp_us;
    uint16_t want = (uint16_t)PBL_MIN(max - count, READ_CHUNK);
    uint16_t n = pbl_sensing_read(&state->client, &urad_s[0][0], want, &timestamp_us);

    if (n == 0U) {
      break;
    }
    if (count == 0U) {
      *timestamp_ms = (uint64_t)(prv_realtime_offset_ms() + (int64_t)(timestamp_us / 1000U));
    }
    for (uint16_t i = 0U; i < n; i++) {
      data[count++] = prv_make_sample(urad_s[i]);
    }
  }

  // 이벤트 하나를 처리했으니 다음 묶음을 알려 달라고 다시 건다
  state->event_posted = false;
  prv_arm(state);
  pbl_sensing_unlock(ACCEL);

  return count;
}

// 최근 샘플 읽기. 자이로를 새로 켜지 않는다
PBL_SYSCALL(int, sys_gyro_manager_peek, (OUT, GyroData *, data)) {
  int32_t urad_s[3];

  pbl_sensing_lock(ACCEL);
  int ret = pbl_sensing_latest(ACCEL, PBL_SENSOR_ANGL_VEL, SCALE_URAD, urad_s, nullptr);
  if (ret == 0) {
    *data = prv_make_sample(urad_s);
  }
  pbl_sensing_unlock(ACCEL);

  return ret;
}

// 끝나는 태스크의 구독을 모두 지운다
void gyro_manager_remove_task_subscriptions(PebbleTask task) {
  pbl_sensing_lock(ACCEL);
  ListNode *node = s_subscribers;
  while (node != nullptr) {
    ListNode *next = node->next;
    GyroManagerState *state = (GyroManagerState *)node;
    if (state->task == task) {
      prv_remove_locked(state);
    }
    node = next;
  }
  pbl_sensing_unlock(ACCEL);
}

// 뒤집어 찼는지 기억한다
void gyro_manager_set_rotated(bool rotated) {
  pbl_sensing_lock(ACCEL);
  s_rotated = rotated;
  pbl_sensing_unlock(ACCEL);
}

#else // !CONFIG_SENSOR_GYRO

// 자이로가 없는 시계용: 모든 호출이 실패로 끝난다

PBL_SYSCALL(GyroManagerState *, sys_gyro_manager_subscribe, (VAL, GyroSamplingRate, rate),
            (VAL, uint32_t, samples_per_update), (VAL, CallbackEventCallback, data_cb),
            (VAL, void *, context)) {
  return nullptr;
}

PBL_SYSCALL(bool, sys_gyro_manager_unsubscribe, (VAL, GyroManagerState *, state)) {
  return false;
}

PBL_SYSCALL(int, sys_gyro_manager_set_sampling_rate, (VAL, GyroManagerState *, state),
            (VAL, GyroSamplingRate, rate)) {
  return -ENOTSUP;
}

PBL_SYSCALL(uint32_t, sys_gyro_manager_read, (VAL, GyroManagerState *, state),
            (OUT_ARRAY, GyroData *, data, max), (VAL, uint32_t, max),
            (OUT, uint64_t *, timestamp_ms)) {
  *timestamp_ms = 0U;
  return 0U;
}

PBL_SYSCALL(int, sys_gyro_manager_peek, (OUT, GyroData *, data)) {
  return -ENOTSUP;
}

void gyro_manager_remove_task_subscriptions(PebbleTask task) {
}

void gyro_manager_set_rotated(bool rotated) {
}

#endif // CONFIG_SENSOR_GYRO
