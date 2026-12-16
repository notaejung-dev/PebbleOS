/* SPDX-FileCopyrightText: 2026 notaejung-dev */
/* SPDX-License-Identifier: Apache-2.0 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <kernel/pebble_tasks.h>

//! @addtogroup Foundation
//! @{
//!   @addtogroup EventService
//!   @{
//!     @addtogroup GyroscopeService
//!
//! \brief 자이로스코프(각속도 센서)를 앱에서 읽는 서비스
//!
//! 자이로는 평소에는 꺼져 있고, 앱이 gyro_data_service_subscribe()로 구독한 동안에만 켜진다.
//! 구독을 끊거나 앱이 끝나면 다시 꺼진다. 값은 초당 밀리도(mdps, 1도/초 = 1000) 단위이고,
//! 축 방향은 가속도계(AccelAxisType)와 같다: X는 시계 오른쪽, Y는 위쪽, Z는 화면 밖으로 나오는
//! 방향이며, 그 축을 기준으로 반시계 방향으로 돌면 양수다.
//!
//! 이 서비스는 notaejung-dev의 커스텀 펌웨어에만 있다. 공식 펌웨어에는 없다.
//!     @{

//! 자이로 샘플 하나: 세 축의 각속도. 단위는 초당 밀리도(mdps)
typedef struct {
  //! X축을 도는 각속도
  int32_t x;
  //! Y축을 도는 각속도
  int32_t y;
  //! Z축을 도는 각속도
  int32_t z;
} GyroData;

//! 고를 수 있는 자이로 샘플링 주기, Hz
typedef enum {
  //! 초당 25번 [기본값]
  GYRO_SAMPLING_25HZ = 25,
  //! 초당 50번
  GYRO_SAMPLING_50HZ = 50,
  //! 초당 100번
  GYRO_SAMPLING_100HZ = 100,
} GyroSamplingRate;

//! 자이로 샘플 묶음이 모일 때마다 불리는 함수
//! @param data 샘플 배열. 함수가 끝나면 사라지므로 필요한 값은 복사해 둘 것
//! @param num_samples 배열에 든 샘플 수
//! @param timestamp 첫 샘플을 잰 시각, 1970년부터의 밀리초
typedef void (*GyroDataHandler)(GyroData *data, uint32_t num_samples, uint64_t timestamp);

//! 자이로 구독을 시작한다. 이때 자이로가 켜진다. 이미 구독 중이면 새 설정으로 바꾼다.
//! @param samples_per_update 한 번에 넘겨받을 샘플 수(1~25). 0이면 1로 친다
//! @param handler 샘플 묶음을 받을 함수
void gyro_data_service_subscribe(uint32_t samples_per_update, GyroDataHandler handler);

//! 자이로 구독을 끝낸다. 다른 구독자가 없으면 자이로가 꺼진다.
void gyro_data_service_unsubscribe(void);

//! 구독 중인 자이로의 샘플링 주기를 바꾼다. 구독 전에 부르면 다음 구독에 쓰인다.
//! @param rate 새 주기
//! @return 0이면 성공, 음수면 지원하지 않는 주기
int gyro_service_set_sampling_rate(GyroSamplingRate rate);

//! 가장 최근 자이로 샘플을 읽는다. 자이로를 새로 켜지는 않으므로 구독 중일 때만 값이 있다.
//! @param[out] data 최근 샘플
//! @return 0이면 성공, 음수면 구독 중이 아니거나 자이로가 없는 시계
int gyro_service_peek(GyroData *data);

//!     @} // end addtogroup GyroscopeService
//!   @} // end addtogroup EventService
//! @} // end addtogroup Foundation

//! @internal
//! 앱마다 하나씩 있는 자이로 구독 상태. 앱 메모리(AppState)에 들어 있다.
typedef struct GyroServiceState {
  //! 커널 쪽 구독 핸들, 구독 중이 아니면 NULL
  struct GyroManagerState *manager_state;
  //! 이벤트에 실어 보내는 표. 구독을 끊어도 처리 중인 이벤트가 있으면 그쪽에서 해제한다
  struct GyroSubscriptionToken *token;
  //! 앱이 등록한 함수
  GyroDataHandler handler;
  //! 샘플링 주기
  GyroSamplingRate rate;
  //! 한 번에 넘겨받을 샘플 수
  uint32_t samples_per_update;
} GyroServiceState;

//! @internal
//! 앱이 시작할 때 상태를 비운다
void gyro_service_state_init(GyroServiceState *state);

//! @internal
//! 앱이 끝날 때 커널 쪽 구독을 지운다. 자이로는 다른 구독자가 없으면 꺼진다
void gyro_service_cleanup_task_session(PebbleTask task);
