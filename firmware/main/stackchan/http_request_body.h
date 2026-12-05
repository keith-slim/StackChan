#pragma once

#include <cstddef>
#include <cstring>
#include <strings.h>

#include <esp_http_server.h>
#include <esp_timer.h>

namespace stackchan::web {

inline bool HasJsonContentType(httpd_req_t* req) {
    constexpr char mime[] = "application/json";
    char value[64]{};
    if (httpd_req_get_hdr_value_str(req, "Content-Type", value, sizeof(value)) != ESP_OK ||
        strncasecmp(value, mime, sizeof(mime) - 1) != 0) return false;
    const char* suffix = value + sizeof(mime) - 1;
    while (*suffix == ' ' || *suffix == '\t') ++suffix;
    return *suffix == '\0' || *suffix == ';';
}

// Buffer capacity includes the terminating byte. This is a deadline for the
// body, checked across calls even if each fragment arrives within the socket timeout.
inline bool ReadBody(httpd_req_t* req, char* body, size_t capacity) {
    const size_t length = req->content_len;
    if (length == 0 || length >= capacity) return false;
    constexpr int64_t kDeadlineUs = 10000000;
    const int64_t deadline = esp_timer_get_time() + kDeadlineUs;
    size_t received = 0;
    while (received < length) {
        if (esp_timer_get_time() >= deadline) return false;
        const int count = httpd_req_recv(req, body + received, length - received);
        if (count == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (count <= 0 || static_cast<size_t>(count) > length - received) return false;
        received += static_cast<size_t>(count);
    }
    if (esp_timer_get_time() >= deadline) return false;
    body[received] = '\0';
    return true;
}

} // namespace stackchan::web
