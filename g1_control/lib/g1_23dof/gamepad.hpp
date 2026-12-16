#ifndef _GAMEPAD_H
#define _GAMEPAD_H

#include <cmath>

// bytecode mapping for raw joystick data
// Unitree Explorer App doesn't matched with this data
// 16b
typedef union
{
    struct
    {
        uint8_t r1 : 1;
        uint8_t l1 : 1;
        uint8_t start : 1;
        uint8_t select : 1;
        uint8_t r2 : 1;
        uint8_t l2 : 1;
        uint8_t f1 : 1;
        uint8_t f2 : 1;
        uint8_t a : 1;
        uint8_t b : 1;
        uint8_t x : 1;
        uint8_t y : 1;
        uint8_t up : 1;
        uint8_t right : 1;
        uint8_t down : 1;
        uint8_t left : 1;
    } components;
    uint16_t value;
} KeySwitchUnion;

// 40 Byte (now used 24B)
typedef struct
{
    uint8_t head[2];
    KeySwitchUnion btn;
    float lx;
    float rx;
    float ry;
    float l2;
    float ly;

    uint8_t idle[16];
} RockerBtnDataStruct;

typedef union
{
    RockerBtnDataStruct rf_rx;
    uint8_t buff[40];
} RemoteDataRx;

class Button
{
public:
    Button() {}

    void update(bool state)
    {
        on_press = state ? state != pressed : false;
        on_release = state ? false : state != pressed;
        pressed = state;
    }

    bool pressed = false;
    bool on_press = false;
    bool on_release = false;
};

class Gamepad
{
public:
    Gamepad() {}

    void update(RockerBtnDataStruct &key_data)
    {
        lx = lx * (1 - smooth) + (std::fabs(key_data.lx) < dead_zone ? 0.0 : key_data.lx) * smooth;
        rx = rx * (1 - smooth) + (std::fabs(key_data.rx) < dead_zone ? 0.0 : key_data.rx) * smooth;
        ry = ry * (1 - smooth) + (std::fabs(key_data.ry) < dead_zone ? 0.0 : key_data.ry) * smooth;
        l2 = l2 * (1 - smooth) + (std::fabs(key_data.l2) < dead_zone ? 0.0 : key_data.l2) * smooth;
        ly = ly * (1 - smooth) + (std::fabs(key_data.ly) < dead_zone ? 0.0 : key_data.ly) * smooth;

        r1.update(key_data.btn.components.r1);
        l1.update(key_data.btn.components.l1);
        start.update(key_data.btn.components.start);
        select.update(key_data.btn.components.select);
        r2.update(key_data.btn.components.r2);
        l2_button.update(key_data.btn.components.l2);
        f1.update(key_data.btn.components.f1);
        f2.update(key_data.btn.components.f2);
        a.update(key_data.btn.components.a);
        b.update(key_data.btn.components.b);
        x.update(key_data.btn.components.x);
        y.update(key_data.btn.components.y);
        up.update(key_data.btn.components.up);
        right.update(key_data.btn.components.right);
        down.update(key_data.btn.components.down);
        left.update(key_data.btn.components.left);
    }

    float lx = 0.;
    float rx = 0.;
    float ry = 0.;
    float l2 = 0.;
    float ly = 0.;

    float smooth = 0.03;
    float dead_zone = 0.01;

    Button r1;
    Button l1;
    Button start;
    Button select;
    Button r2;
    Button l2_button;
    Button f1;
    Button f2;
    Button a;
    Button b;
    Button x;
    Button y;
    Button up;
    Button right;
    Button down;
    Button left;
};

#endif //_GAMEPAD_H