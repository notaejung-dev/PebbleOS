// 자이로 시험 앱: 커스텀 펌웨어의 자이로 API로 세 축 각속도를 화면에 띄운다.
//
// - 위: 앱이 켜지면 25 Hz로 자이로를 구독한다 (이때만 자이로가 켜진다).
// - SELECT 버튼: 샘플링 주기를 25 → 50 → 100 Hz로 바꾼다.
// - UP 버튼: 구독을 끊었다 다시 건다 (자이로가 꺼졌다 켜지는지 시험).
// - DOWN 버튼: 화면의 최대값 기록을 지운다.

#include <pebble.h>

// 한 번에 받을 샘플 수
#define SAMPLES_PER_UPDATE 5

static Window *s_window;
static TextLayer *s_title_layer;
static TextLayer *s_values_layer;
static TextLayer *s_status_layer;

// 화면에 쓸 글자 버퍼
static char s_values_text[128];
static char s_status_text[64];

// 지금 상태
static GyroSamplingRate s_rate = GYRO_SAMPLING_25HZ;
static bool s_subscribed;
static uint32_t s_batches;
// 가장 큰 절대값 (mdps)
static int32_t s_peak;

// mdps를 "123.4" 같은 도/초 글자로 바꾼다 (Pebble printf에는 실수가 없다)
static void prv_format_dps(char *buf, size_t size, int32_t mdps) {
  const char *sign = (mdps < 0) ? "-" : " ";
  int32_t a = (mdps < 0) ? -mdps : mdps;
  snprintf(buf, size, "%s%ld.%ld", sign, (long)(a / 1000), (long)((a % 1000) / 100));
}

// 아래쪽 상태 줄을 다시 쓴다
static void prv_update_status(void) {
  snprintf(s_status_text, sizeof(s_status_text), "%s %d Hz\nbatches %lu",
           s_subscribed ? "ON" : "OFF", (int)s_rate, (unsigned long)s_batches);
  text_layer_set_text(s_status_layer, s_status_text);
}

// 자이로 샘플 묶음을 받는다: 묶음의 평균을 화면에 띄운다
static void prv_gyro_handler(GyroData *data, uint32_t num_samples, uint64_t timestamp) {
  int32_t sx = 0, sy = 0, sz = 0;
  for (uint32_t i = 0; i < num_samples; i++) {
    sx += data[i].x;
    sy += data[i].y;
    sz += data[i].z;
    int32_t m = data[i].x < 0 ? -data[i].x : data[i].x;
    if (data[i].y > m || -data[i].y > m) m = data[i].y < 0 ? -data[i].y : data[i].y;
    if (data[i].z > m || -data[i].z > m) m = data[i].z < 0 ? -data[i].z : data[i].z;
    if (m > s_peak) s_peak = m;
  }
  sx /= (int32_t)num_samples;
  sy /= (int32_t)num_samples;
  sz /= (int32_t)num_samples;

  char x[16], y[16], z[16], p[16];
  prv_format_dps(x, sizeof(x), sx);
  prv_format_dps(y, sizeof(y), sy);
  prv_format_dps(z, sizeof(z), sz);
  prv_format_dps(p, sizeof(p), s_peak);
  snprintf(s_values_text, sizeof(s_values_text), "X %s\nY %s\nZ %s\npeak %s", x, y, z, p);
  text_layer_set_text(s_values_layer, s_values_text);

  s_batches++;
  prv_update_status();
}

// 구독을 시작한다. 실패하면 화면에 알린다
static void prv_subscribe(void) {
  gyro_service_set_sampling_rate(s_rate);
  gyro_data_service_subscribe(SAMPLES_PER_UPDATE, prv_gyro_handler);
  s_subscribed = true;
  prv_update_status();
}

// 구독을 끝낸다
static void prv_unsubscribe(void) {
  gyro_data_service_unsubscribe();
  s_subscribed = false;
  text_layer_set_text(s_values_layer, "gyro off");
  prv_update_status();
}

// SELECT: 샘플링 주기 바꾸기
static void prv_select_click(ClickRecognizerRef recognizer, void *context) {
  s_rate = (s_rate == GYRO_SAMPLING_25HZ)   ? GYRO_SAMPLING_50HZ
           : (s_rate == GYRO_SAMPLING_50HZ) ? GYRO_SAMPLING_100HZ
                                            : GYRO_SAMPLING_25HZ;
  if (gyro_service_set_sampling_rate(s_rate) != 0) {
    text_layer_set_text(s_values_layer, "rate change failed");
  }
  prv_update_status();
}

// UP: 구독 끄기/켜기
static void prv_up_click(ClickRecognizerRef recognizer, void *context) {
  if (s_subscribed) {
    prv_unsubscribe();
  } else {
    prv_subscribe();
  }
}

// DOWN: 최대값 기록 지우기
static void prv_down_click(ClickRecognizerRef recognizer, void *context) {
  s_peak = 0;
}

// 버튼 연결
static void prv_click_config(void *context) {
  window_single_click_subscribe(BUTTON_ID_SELECT, prv_select_click);
  window_single_click_subscribe(BUTTON_ID_UP, prv_up_click);
  window_single_click_subscribe(BUTTON_ID_DOWN, prv_down_click);
}

// 글자 칸 하나 만들기
static TextLayer *prv_text_layer(Layer *root, GRect frame, const char *font, GTextAlignment align) {
  TextLayer *layer = text_layer_create(frame);
  text_layer_set_background_color(layer, GColorClear);
  text_layer_set_text_color(layer, GColorWhite);
  text_layer_set_font(layer, fonts_get_system_font(font));
  text_layer_set_text_alignment(layer, align);
  layer_add_child(root, text_layer_get_layer(layer));
  return layer;
}

// 화면을 만든다
static void prv_window_load(Window *window) {
  Layer *root = window_get_root_layer(window);
  GRect b = layer_get_bounds(root);

  s_title_layer = prv_text_layer(root, GRect(0, 4, b.size.w, 30), FONT_KEY_GOTHIC_24_BOLD,
                                 GTextAlignmentCenter);
  text_layer_set_text(s_title_layer, "Gyro deg/s");

  s_values_layer = prv_text_layer(root, GRect(10, 36, b.size.w - 20, 130), FONT_KEY_GOTHIC_28,
                                  GTextAlignmentLeft);
  text_layer_set_text(s_values_layer, "waiting...");

  s_status_layer = prv_text_layer(root, GRect(0, b.size.h - 56, b.size.w, 52),
                                  FONT_KEY_GOTHIC_18, GTextAlignmentCenter);

  prv_subscribe();

  // 자이로가 없는 펌웨어면 구독이 조용히 실패하므로 peek으로 한 번 더 확인한다
  GyroData probe;
  if (gyro_service_peek(&probe) != 0) {
    // 막 켜진 직후에는 아직 값이 없을 수 있다. 첫 묶음이 오면 덮어쓴다
    text_layer_set_text(s_values_layer, "waiting...\n(no data yet)");
  }
}

// 화면을 치운다. 앱이 끝나면 펌웨어가 구독을 지우지만, 여기서도 끊어 둔다
static void prv_window_unload(Window *window) {
  gyro_data_service_unsubscribe();
  text_layer_destroy(s_title_layer);
  text_layer_destroy(s_values_layer);
  text_layer_destroy(s_status_layer);
}

int main(void) {
  s_window = window_create();
  window_set_background_color(s_window, GColorBlack);
  window_set_click_config_provider(s_window, prv_click_config);
  window_set_window_handlers(s_window, (WindowHandlers){
    .load = prv_window_load,
    .unload = prv_window_unload,
  });
  window_stack_push(s_window, true);
  app_event_loop();
  window_destroy(s_window);
}
