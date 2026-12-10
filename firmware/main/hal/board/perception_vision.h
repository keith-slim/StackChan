#pragma once
#include <cJSON.h>
#include <cmath>
#include <cstring>
#include <limits>
#include <stackchan/port_stage1/face_filter_guard.h>

namespace stackchan::perception {
enum class Gaze { Unknown, Contact, Away };
inline constexpr float kMinimumFaceScore = 0.55f;
struct VisionObservation {
    float center_x=0.5f, center_y=0.5f, score=0, face_height=0;
    float body_target_x=0.5f, body_target_y=0.5f, body_score=0;
    bool valid_frame=false, face_detected=false;
    Gaze gaze=Gaze::Unknown;
};
inline bool JsonNumber(const cJSON* item, double min, double max, float& value)
{
    if (!cJSON_IsNumber(item) || !std::isfinite(item->valuedouble) ||
        item->valuedouble < min || item->valuedouble > max) return false;
    value = static_cast<float>(item->valuedouble);
    return true;
}

inline bool JsonPoint(const cJSON* point, float& x, float& y)
{
    return cJSON_IsArray(point) &&
           JsonNumber(cJSON_GetArrayItem(point, 0), 0, 1, x) &&
           JsonNumber(cJSON_GetArrayItem(point, 1), 0, 1, y);
}

inline VisionObservation ReadVision(cJSON* root, bool request_gaze,
                                    float minimum_face=kMinimumFaceScore,
                                    bool use_face=true, bool use_body=true) {
    VisionObservation out;
    auto& [center_x, center_y, score, face_height, body_target_x, body_target_y, body_score, valid_frame, face_detected, gaze] = out;
    cJSON* faces     = root ? cJSON_GetObjectItemCaseSensitive(root, "faces") : nullptr;
    valid_frame = cJSON_IsArray(faces) || (root && cJSON_IsArray(cJSON_GetObjectItemCaseSensitive(root, "bodies")));
    cJSON* best      = nullptr;
    float best_score = -1.0f;
    if (cJSON_IsArray(faces)) {
        cJSON* face = nullptr;
        cJSON_ArrayForEach(face, faces)
        {
            float candidate = 0.0f;
            if (JsonNumber(cJSON_GetObjectItemCaseSensitive(face, "score"), 0, 1, candidate) && candidate > best_score) {
                best       = face;
                best_score = candidate;
            }
        }
    }
    const bool ok = best && JsonPoint(cJSON_GetObjectItemCaseSensitive(best, "center"), center_x, center_y);
    if (ok) score = best_score;
    float image_height = 0.0f;
    if (ok && request_gaze) {
        const auto* result = cJSON_GetObjectItemCaseSensitive(best, "gaze");
        const char* state = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(result, "state"));
        if (state && std::strcmp(state, "contact") == 0) gaze = Gaze::Contact;
        else if (state && std::strcmp(state, "away") == 0) gaze = Gaze::Away;
    }
    constexpr double max_float = std::numeric_limits<float>::max();
    if (ok && JsonNumber(cJSON_GetObjectItemCaseSensitive(root, "height"), 1, max_float, image_height)) {
        cJSON* box = cJSON_GetObjectItemCaseSensitive(best, "bbox");
        if (cJSON_IsArray(box)) {
            float top = 0.0f, bottom = 0.0f;
            if (JsonNumber(cJSON_GetArrayItem(box, 1), -max_float, max_float, top) &&
                JsonNumber(cJSON_GetArrayItem(box, 3), -max_float, max_float, bottom))
                face_height = stackchan::stage1::NormalizedFaceHeight(top, bottom, image_height);
        }
    }
    if (use_body && (!use_face || !ok || score < minimum_face)) {
        cJSON* bodies = root ? cJSON_GetObjectItemCaseSensitive(root, "bodies") : nullptr;
        cJSON* body   = nullptr;
        float best_body_score = -1.0f;
        if (cJSON_IsArray(bodies)) {
            cJSON* candidate_body = nullptr;
            cJSON_ArrayForEach(candidate_body, bodies)
            {
                float candidate_score = 0.0f;
                if (JsonNumber(cJSON_GetObjectItemCaseSensitive(candidate_body, "score"), 0, 1, candidate_score) && candidate_score > best_body_score) {
                    body            = candidate_body;
                    best_body_score = candidate_score;
                }
            }
        }
        if (body && JsonPoint(cJSON_GetObjectItemCaseSensitive(body, "head_hint"), body_target_x, body_target_y))
            body_score = best_body_score;
    }
    face_detected = ok && use_face;
    return out;
}
} // namespace stackchan::perception
