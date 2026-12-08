/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../../avatar/avatar.h"
#include "../../avatar/elements/feature.h"
#include <lvgl.h>
#include <smooth_lvgl.hpp>
#include <memory>
#include "../../../controllers/subtitle/caption_presentation.h"

namespace stackchan::avatar {

/**
 * @brief
 *
 */
class DefaultAvatar : public Avatar {
public:
    lv_color_t primaryColor   = lv_color_white();
    lv_color_t secondaryColor = lv_color_black();

    void init(lv_obj_t* parent, const lv_font_t* font = &lv_font_montserrat_16);
    uitk::lvgl_cpp::Container* getPanel() const;
    void setEmotion(const Emotion& emotion) override;
    void update() override;

private:
    std::unique_ptr<uitk::lvgl_cpp::Container> _pannel;
    // Keep S3 emotion decorations separate from pet/IMU decorators so
    // replacing an expression never destroys an unrelated reaction.
    std::unique_ptr<Decorator> _s3_decoration_one;
    std::unique_ptr<Decorator> _s3_decoration_two;
    lv_obj_t* _low_battery_lines[3]{};
    bool _low_eye_visible[2]{true, true};
    bool _low_mouth_visible = true;
};

/**
 * @brief
 *
 */
class DefaultEyes : public Feature {
public:
    DefaultEyes(lv_obj_t* parent, lv_color_t primaryColor, lv_color_t secondaryColor, bool isLeftEye);
    ~DefaultEyes();

    void setPosition(const uitk::Vector2i& position) override;
    void setWeight(int weight) override;
    void setRotation(int rotation) override;
    void setEmotion(const Emotion& emotion) override;
    void setVisible(bool visible) override;
    void setSize(int size) override;

private:
    bool _is_left_eye    = false;
    bool _smiling = false;
    int _eyelid_offset_y = 0;

    std::unique_ptr<uitk::lvgl_cpp::Container> _container;
    std::unique_ptr<uitk::lvgl_cpp::Container> _eye;
    std::unique_ptr<uitk::lvgl_cpp::Container> _eyelid;
};

/**
 * @brief
 *
 */
class DefaultMouth : public Feature {
public:
    DefaultMouth(lv_obj_t* parent, lv_color_t primaryColor, lv_color_t secondaryColor);
    ~DefaultMouth();

    void setPosition(const uitk::Vector2i& position) override;
    void setWeight(int weight) override;
    void setRotation(int rotation) override;
    void setVisible(bool visible) override;
    // Read-only LVGL reference for Stage1 quiet tape alignment.
    lv_obj_t* getObject() const { return _mouth ? _mouth->get() : nullptr; }

private:
    std::unique_ptr<uitk::lvgl_cpp::Container> _mouth;
};

/**
 * @brief
 *
 */
class DefaultSpeechBubble : public SpeechBubble {
public:
    DefaultSpeechBubble(lv_obj_t* parent, lv_color_t primaryColor, lv_color_t secondaryColor, const lv_font_t* font);
    ~DefaultSpeechBubble();

    void setSpeech(std::string_view text) override;
    void clearSpeech() override;
    void refreshGlyphs() override;
    uint32_t presentationRevision() const override { return presentation_.Revision(); }
    bool reservePresentation() override;
    void releaseUnusedPresentation() override { presentation_.ReleaseReservation(); }
    void setVisible(bool visible) override;
    void setTextFont(void* font) override;
    std::vector<std::string> splitSubtitle(std::string_view text) const override;
    uint32_t getDisplayDurationMs() const override
    {
        return _display_duration_ms;
    }

private:
    std::unique_ptr<uitk::lvgl_cpp::Container> _container;
    std::unique_ptr<uitk::lvgl_cpp::Image> _arrow;
    std::unique_ptr<uitk::lvgl_cpp::Container> _bubble;
    void updateSpeechLayout(const char* text);
    std::unique_ptr<uitk::lvgl_cpp::Label> _text;
    uint32_t _display_duration_ms = 1700;
    stage1::CaptionPresentation presentation_;
};

}  // namespace stackchan::avatar
