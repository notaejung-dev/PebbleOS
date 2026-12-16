/* SPDX-FileCopyrightText: 2026 notaejung-dev */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <applib/gyro_service.h>
#include <kernel/events.h>
#include <kernel/pebble_tasks.h>

/**
 * @defgroup services_gyro_manager Gyroscope manager
 * @ingroup services
 * @brief 앱에게 자이로 값을 나눠 주는 커널 쪽 관리자.
 *
 * 구독자 하나가 sensing 서브시스템의 클라이언트 하나다. 구독자가 하나도 없으면 sensing이 자이로를
 * 샘플링하지 않으므로 자이로는 꺼져 있다. 샘플이 구독자가 원한 수만큼 모이면 구독한 앱의 태스크로
 * 콜백 이벤트를 하나 보낸다. 앱은 그 콜백에서 sys_gyro_manager_read()로 샘플을 가져가고, 그때 다음
 * 묶음을 기다리기 시작한다.
 * @{
 */

/** @brief 커널 쪽 구독 핸들. 앱에서는 속을 볼 수 없다. */
typedef struct GyroManagerState GyroManagerState;

/** @brief 한 번에 넘겨받을 수 있는 가장 많은 샘플 수. */
#define GYRO_MAX_SAMPLES_PER_UPDATE 25U

/**
 * @brief 구독을 만든다. 이때 자이로가 켜진다.
 *
 * @param rate 샘플링 주기. 지원하지 않는 값이면 25 Hz로 친다.
 * @param samples_per_update 콜백 한 번에 모일 샘플 수, 1부터 GYRO_MAX_SAMPLES_PER_UPDATE까지.
 * @param data_cb 샘플이 모이면 구독한 태스크에서 불릴 함수.
 * @param context data_cb에 넘길 값.
 * @return 구독 핸들, 자이로가 없거나 실패하면 NULL.
 */
GyroManagerState *sys_gyro_manager_subscribe(GyroSamplingRate rate, uint32_t samples_per_update,
                                             CallbackEventCallback data_cb, void *context);

/**
 * @brief 구독을 지운다. 다른 구독자가 없으면 자이로가 꺼진다.
 *
 * @return 이 구독의 콜백 이벤트가 아직 큐에 남아 있으면 true.
 */
bool sys_gyro_manager_unsubscribe(GyroManagerState *state);

/** @brief 샘플링 주기를 바꾼다. 0이면 성공, 지원하지 않는 주기면 음수. */
int sys_gyro_manager_set_sampling_rate(GyroManagerState *state, GyroSamplingRate rate);

/**
 * @brief 모인 샘플을 가져가고 다음 묶음을 기다린다.
 *
 * @param state 구독 핸들.
 * @param[out] data 샘플을 받을 배열.
 * @param max 배열 크기.
 * @param[out] timestamp_ms 첫 샘플 시각, 1970년부터의 밀리초.
 * @return 가져간 샘플 수.
 */
uint32_t sys_gyro_manager_read(GyroManagerState *state, GyroData *data, uint32_t max,
                               uint64_t *timestamp_ms);

/** @brief 최근 샘플을 읽는다. 0이면 성공, 구독자가 없어 자이로가 꺼져 있으면 음수. */
int sys_gyro_manager_peek(GyroData *data);

/** @brief 끝나는 태스크의 구독을 모두 지운다. */
void gyro_manager_remove_task_subscriptions(PebbleTask task);

/** @brief 시계를 뒤집어 찼을 때 X, Y축 방향을 뒤집는다. 가속도계와 같은 규칙이다. */
void gyro_manager_set_rotated(bool rotated);

/** @} */
