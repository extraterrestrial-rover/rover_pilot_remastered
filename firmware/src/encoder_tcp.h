#pragma once

#include <esp_timer.h>
#include <lwip/sockets.h>
#include "encoders.h"

namespace encoders {

struct Counters {
  pcnt_unit_handle_t front;
  pcnt_unit_handle_t rear;
};

// Subtract modulo 2^32 so counter rollover still yields the signed change.
inline double ticks_per_second(int current, int previous, int64_t elapsed_us) {
  const int32_t delta = static_cast<uint32_t>(current) - static_cast<uint32_t>(previous);
  return delta * 1000000.0 / elapsed_us;
}

// Keep TCP setup, backpressure and socket teardown off the motor control task.
// Wire format: front_ticks_per_second rear_ticks_per_second LF (signed decimal).
inline void stream_task(void* arg) {
  const auto& counters = *static_cast<Counters*>(arg);
  int previous_front = 0, previous_rear = 0;
  int64_t previous_us = 0;
  const uint8_t base[] = {BASE_IP_OCTETS};
  sockaddr_in local = {};
  local.sin_family = AF_INET;
  local.sin_port = htons(ENCODER_TCP_PORT);
  int server = -1;
  int client = -1;
  for (;;) {
    if (server < 0) {
      server = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
      if (server < 0 || lwip_bind(server, reinterpret_cast<sockaddr*>(&local), sizeof(local)) ||
          lwip_listen(server, 1) || lwip_fcntl(server, F_SETFL, O_NONBLOCK) < 0) {
        if (server >= 0) lwip_close(server);
        server = -1;
        delay(2000);
        continue;
      }
    }
    sockaddr_in peer = {};
    socklen_t size = sizeof(peer);
    int incoming = lwip_accept(server, reinterpret_cast<sockaddr*>(&peer), &size);
    if (incoming >= 0) {
      if (memcmp(&peer.sin_addr.s_addr, base, sizeof(base)) == 0) {
        // Replace a stale connection immediately when the launch process reconnects.
        if (client >= 0) lwip_close(client);
        client = incoming;
      } else {
        lwip_close(incoming);
      }
    }
    // Sample even without a client, so reconnecting never averages over the outage.
    const int64_t now = esp_timer_get_time();
    if (previous_us == 0 || now - previous_us >= 1000000) {
      int front, rear;
      if (pcnt_unit_get_count(counters.front, &front) == ESP_OK &&
          pcnt_unit_get_count(counters.rear, &rear) == ESP_OK) {
        if (previous_us && client >= 0) {
          const int64_t elapsed = now - previous_us;
          char line[48];
          const int length = snprintf(line, sizeof(line), "%.1f %.1f\n",
                                      ticks_per_second(front, previous_front, elapsed),
                                      ticks_per_second(rear, previous_rear, elapsed));
          if (lwip_send(client, line, length, MSG_DONTWAIT) != length) {
            lwip_close(client);
            client = -1;
          }
        }
        previous_front = front;
        previous_rear = rear;
        previous_us = now;
      }
    }
    delay(STATUS_PERIOD_MS);
  }
}

inline void start_stream() {
  static Counters counters{start(kFrontEncoder), start(kRearEncoder)};
  if (xTaskCreate(stream_task, "encoder_tcp", 4096, &counters, 1, nullptr) != pdPASS) {
    Serial.println("Could not start encoder TCP task");
  }
}

}  // namespace encoders
