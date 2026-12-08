/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "element.h"
#include <string_view>
#include <string>
#include <cstdint>
#include <vector>

namespace stackchan::avatar {

/**
 * @brief Speech bubble base class
 *
 */
class SpeechBubble : public Element {
public:
    virtual ~SpeechBubble() = default;

    virtual void setSpeech(std::string_view text)
    {
    }

    virtual void clearSpeech()
    {
    }

    virtual uint32_t presentationRevision() const { return 0; }
    virtual bool reservePresentation() { return true; }
    virtual void releaseUnusedPresentation() {}
    virtual void refreshGlyphs() {}

    virtual void setTextFont(void* font)
    {
    }
    virtual std::vector<std::string> splitSubtitle(std::string_view text) const
    {
        return {std::string(text)};
    }

    virtual uint32_t getDisplayDurationMs() const
    {
        return 1700;
    }
};

}  // namespace stackchan::avatar
