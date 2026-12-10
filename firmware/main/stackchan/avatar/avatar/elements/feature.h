/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "element.h"

namespace stackchan::avatar {

/**
 * @brief Feature base class
 *
 */
class Feature : public Element {
public:
    /**
     * @brief A normalized value representing the intensity of eyes, mouth, or other
     *
     * @param weight 0~100
     */
    virtual void setWeight(int weight)
    {
        _weight = uitk::clamp(weight, 0, 100);
    }
    virtual int getWeight()
    {
        return _weight;
    }

    /**
     * @brief A normalized value representing the size of eyes, 0 for normal size
     *
     * @param size -100~100
     */
    virtual void setSize(int size)
    {
        _size = uitk::clamp(size, -100, 100);
    }
    virtual int getSize()
    {
        return _size;
    }

    // Display-only layers; snapshots retain logical geometry and weight.
    void setBreathOffset(int offset) {
        if (_breath_offset == offset) return;
        _breath_offset = offset;
        setPosition(getPosition());
    }
    uitk::Vector2i presentationPosition() const {
        auto position = _position;
        position.y = uitk::clamp(position.y + _breath_offset, -100, 100);
        return position;
    }
    void setBlinkClosed(bool closed) {
        if (_blink_closed == closed) return;
        _blink_closed = closed;
        setWeight(getWeight());
    }
    int presentationWeight() const { return _blink_closed ? 25 : _weight; }

protected:
    int _breath_offset = 0;
    bool _blink_closed = false;
    int _weight = 0;
    int _size   = 0;
};

}  // namespace stackchan::avatar
