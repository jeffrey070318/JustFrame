/**
 * @file buzzer_tunes.hpp
 * @brief 独立可选蜂鸣器曲库（inline constexpr，未引用曲目在 --gc-sections 下占 0 字节 Flash）。
 */

#pragma once

#include "buzzer.hpp"

namespace jf::tunes {

using N = BuzzerNote;

/* 常用报警节拍预设。 */
inline constexpr BuzzerBeep kBeepShort{2700.0f, 80u, 80u, 1u, 0u};
inline constexpr BuzzerBeep kBeepDouble{2700.0f, 80u, 80u, 2u, 400u};
inline constexpr BuzzerBeep kBeepWarning{2400.0f, 120u, 80u, 3u, 500u};
inline constexpr BuzzerBeep kBeepCritical{3200.0f, 200u, 100u, 1u, 0u};

/* 系统开机与就绪短提示音（2 字节/音符，断奏由门控自动生成）。 */
inline constexpr BuzzerNote kDjiBootNotes[] = {
    N::Make(note::kC6, 5u),
    N::Make(note::kD6, 5u),
    N::Make(note::kE6, 9u),
};
inline constexpr BuzzerScore kDjiBoot = MakeScore(kDjiBootNotes, 250u, 8u, 80u);

inline constexpr BuzzerNote kDjiReadyNotes[] = {
    N::Make(note::kG5, 4u),
    N::Make(note::kG6, 8u),
};
inline constexpr BuzzerScore kDjiReady = MakeScore(kDjiReadyNotes, 150u, 8u, 80u);

inline constexpr BuzzerNote kWinXpBootNotes[] = {
    N::Make(note::kEb6, 3u),
    N::Make(note::kEb5, 3u),
    N::Make(note::kBb5, 7u),
    N::Make(note::kAb5, 3u),
    N::Make(note::kEb6, 3u),
    N::Make(note::kBb5, 8u),
};
inline constexpr BuzzerScore kWinXpBoot = MakeScore(kWinXpBootNotes, 150u, 8u, 85u);

inline constexpr BuzzerNote kWinXpReadyNotes[] = {
    N::Make(note::kAb5, 2u),
    N::Make(note::kG5, 2u),
    N::Make(note::kEb5, 2u),
    N::Make(note::kBb5, 3u),
    N::Make(note::kEb6, 6u),
};
inline constexpr BuzzerScore kWinXpReady = MakeScore(kWinXpReadyNotes, 150u, 7u, 85u);

inline constexpr BuzzerNote kMarioCoinNotes[] = {
    N::Make(note::kB5, 2u, true),
    N::Make(note::kE6, 9u),
};
inline constexpr BuzzerScore kMarioCoin = MakeScore(kMarioCoinNotes, 188u, 8u, 85u);

inline constexpr BuzzerNote kMario1UpNotes[] = {
    N::Make(note::kE5, 2u),
    N::Make(note::kG5, 2u),
    N::Make(note::kE6, 2u),
    N::Make(note::kC6, 2u),
    N::Make(note::kD6, 2u),
    N::Make(note::kG6, 3u),
};
inline constexpr BuzzerScore kMario1Up = MakeScore(kMario1UpNotes, 125u, 8u, 85u);

inline constexpr BuzzerNote kZeldaSecretNotes[] = {
    N::Make(note::kG5, 2u),
    N::Make(note::kGb5, 2u),
    N::Make(note::kEb5, 2u),
    N::Make(note::kA4, 2u),
    N::Make(note::kAb4, 2u),
    N::Make(note::kE5, 2u),
    N::Make(note::kAb5, 2u),
    N::Make(note::kC6, 5u),
};
inline constexpr BuzzerScore kZeldaSecret = MakeScore(kZeldaSecretNotes, 150u, 8u, 88u);

inline constexpr BuzzerNote kMechaScanNotes[] = {
    N::Make(note::kC5, 2u),
    N::Make(note::kG5, 2u),
    N::Make(note::kC6, 2u),
    N::Make(note::kE6, 2u),
    N::Make(note::kG6, 3u),
    N::Make(note::kC7, 8u),
};
inline constexpr BuzzerScore kMechaScan = MakeScore(kMechaScanNotes, 188u, 8u, 85u);

/* 经典乐曲主旋律（2 字节紧凑编码，单曲约 50~160 B Flash）。 */

/* 超级马里奥兄弟主旋律（tpb=12，支持四分三连音）。 */
inline constexpr BuzzerNote kMarioThemeNotes[] = {
    N::Make(note::kE6, 6u),  N::Make(note::kE6, 6u),  N::Rest(6u),
    N::Make(note::kE6, 6u),  N::Rest(6u),             N::Make(note::kC6, 6u),
    N::Make(note::kE6, 12u), N::Make(note::kG6, 12u), N::Rest(12u),
    N::Make(note::kG5, 12u), N::Rest(12u),
    N::Make(note::kC6, 12u), N::Rest(6u),             N::Make(note::kG5, 6u),
    N::Rest(12u),            N::Make(note::kE5, 12u), N::Rest(6u),
    N::Make(note::kA5, 6u),  N::Rest(6u),             N::Make(note::kB5, 6u),
    N::Rest(6u),             N::Make(note::kBb5, 6u), N::Make(note::kA5, 12u),
    N::Make(note::kG5, 8u),  N::Make(note::kE6, 8u),  N::Make(note::kG6, 8u),
    N::Make(note::kA6, 12u), N::Make(note::kF6, 6u),  N::Make(note::kG6, 6u),
    N::Rest(6u),             N::Make(note::kE6, 12u), N::Make(note::kC6, 6u),
    N::Make(note::kD6, 6u),  N::Make(note::kB5, 12u), N::Rest(6u),
};
inline constexpr BuzzerScore kMarioTheme = MakeScore(kMarioThemeNotes, 200u, 12u, 80u);

/* 星球大战《帝国进行曲》经典主乐段。 */
inline constexpr BuzzerNote kImperialMarchNotes[] = {
    N::Make(note::kG5, 12u),  N::Make(note::kG5, 12u),  N::Make(note::kG5, 12u),
    N::Make(note::kEb5, 9u),  N::Make(note::kBb5, 3u),  N::Make(note::kG5, 12u),
    N::Make(note::kEb5, 9u),  N::Make(note::kBb5, 3u),  N::Make(note::kG5, 24u),
    N::Make(note::kD6, 12u),  N::Make(note::kD6, 12u),  N::Make(note::kD6, 12u),
    N::Make(note::kEb6, 9u),  N::Make(note::kBb5, 3u),  N::Make(note::kGb5, 12u),
    N::Make(note::kEb5, 9u),  N::Make(note::kBb5, 3u),  N::Make(note::kG5, 24u),
    N::Make(note::kG6, 12u),  N::Make(note::kG5, 9u),   N::Make(note::kG5, 3u),
    N::Make(note::kG6, 12u),  N::Make(note::kGb6, 9u),  N::Make(note::kF6, 3u),
    N::Make(note::kE6, 3u),   N::Make(note::kEb6, 3u),  N::Make(note::kE6, 6u),
    N::Rest(6u),              N::Make(note::kAb5, 6u),  N::Make(note::kDb6, 12u),
    N::Make(note::kC6, 9u),   N::Make(note::kB5, 3u),   N::Make(note::kBb5, 3u),
    N::Make(note::kA5, 3u),   N::Make(note::kBb5, 6u),  N::Rest(6u),
    N::Make(note::kEb5, 6u),  N::Make(note::kGb5, 12u), N::Make(note::kEb5, 9u),
    N::Make(note::kGb5, 3u),  N::Make(note::kBb5, 12u), N::Make(note::kG5, 9u),
    N::Make(note::kBb5, 3u),  N::Make(note::kD6, 24u),
};
inline constexpr BuzzerScore kImperialMarch = MakeScore(kImperialMarchNotes, 104u, 12u, 82u);

/* 贝多芬《欢乐颂》主旋律。 */
inline constexpr BuzzerNote kOdeToJoyNotes[] = {
    N::Make(note::kE5, 4u), N::Make(note::kE5, 4u), N::Make(note::kF5, 4u), N::Make(note::kG5, 4u),
    N::Make(note::kG5, 4u), N::Make(note::kF5, 4u), N::Make(note::kE5, 4u), N::Make(note::kD5, 4u),
    N::Make(note::kC5, 4u), N::Make(note::kC5, 4u), N::Make(note::kD5, 4u), N::Make(note::kE5, 4u),
    N::Make(note::kE5, 6u), N::Make(note::kD5, 2u), N::Make(note::kD5, 8u),
    N::Make(note::kE5, 4u), N::Make(note::kE5, 4u), N::Make(note::kF5, 4u), N::Make(note::kG5, 4u),
    N::Make(note::kG5, 4u), N::Make(note::kF5, 4u), N::Make(note::kE5, 4u), N::Make(note::kD5, 4u),
    N::Make(note::kC5, 4u), N::Make(note::kC5, 4u), N::Make(note::kD5, 4u), N::Make(note::kE5, 4u),
    N::Make(note::kD5, 6u), N::Make(note::kC5, 2u), N::Make(note::kC5, 8u),
};
inline constexpr BuzzerScore kOdeToJoy = MakeScore(kOdeToJoyNotes, 120u, 4u, 86u);

/* 诺基亚经典铃声（Gran Vals）。 */
inline constexpr BuzzerNote kNokiaTuneNotes[] = {
    N::Make(note::kE6, 2u),  N::Make(note::kD6, 2u),  N::Make(note::kFs5, 4u),
    N::Make(note::kGs5, 4u), N::Make(note::kCs6, 2u), N::Make(note::kB5, 2u),
    N::Make(note::kD5, 4u),  N::Make(note::kE5, 4u),  N::Make(note::kB5, 2u),
    N::Make(note::kA5, 2u),  N::Make(note::kCs5, 4u), N::Make(note::kE5, 4u),
    N::Make(note::kA5, 8u),
};
inline constexpr BuzzerScore kNokiaTune = MakeScore(kNokiaTuneNotes, 180u, 4u, 85u);

/* 久石让《天空之城》主旋律。 */
inline constexpr BuzzerNote kCastleInTheSkyNotes[] = {
    N::Make(note::kA5, 2u),  N::Make(note::kB5, 2u),  N::Make(note::kC6, 6u),
    N::Make(note::kB5, 2u),  N::Make(note::kC6, 4u),  N::Make(note::kE6, 4u),
    N::Make(note::kB5, 12u), N::Make(note::kE5, 2u),  N::Make(note::kE5, 2u),
    N::Make(note::kA5, 6u),  N::Make(note::kG5, 2u),  N::Make(note::kA5, 4u),
    N::Make(note::kC6, 4u),  N::Make(note::kG5, 12u), N::Rest(2u),
    N::Make(note::kE5, 2u),  N::Make(note::kF5, 6u),  N::Make(note::kE5, 2u),
    N::Make(note::kF5, 2u),  N::Make(note::kC6, 6u),  N::Make(note::kE5, 10u),
    N::Make(note::kC6, 2u),  N::Make(note::kC6, 2u),  N::Make(note::kC6, 2u),
    N::Make(note::kB5, 6u),  N::Make(note::kFs5, 2u), N::Make(note::kFs5, 4u),
    N::Make(note::kB5, 4u),  N::Make(note::kB5, 12u),
    N::Make(note::kA5, 2u),  N::Make(note::kB5, 2u),  N::Make(note::kC6, 6u),
    N::Make(note::kB5, 2u),  N::Make(note::kC6, 4u),  N::Make(note::kE6, 4u),
    N::Make(note::kB5, 12u), N::Make(note::kE5, 2u),  N::Make(note::kE5, 2u),
    N::Make(note::kA5, 6u),  N::Make(note::kG5, 2u),  N::Make(note::kA5, 4u),
    N::Make(note::kC6, 4u),  N::Make(note::kG5, 12u), N::Rest(2u),
    N::Make(note::kE5, 2u),  N::Make(note::kF5, 4u),  N::Make(note::kC6, 2u),
    N::Make(note::kB5, 6u),  N::Make(note::kC6, 4u),  N::Make(note::kD6, 2u),
    N::Make(note::kE6, 2u),  N::Make(note::kC6, 12u), N::Make(note::kC6, 2u),
    N::Make(note::kB5, 2u),  N::Make(note::kA5, 2u),  N::Make(note::kB5, 4u),
    N::Make(note::kGs5, 4u), N::Make(note::kA5, 12u),
};
inline constexpr BuzzerScore kCastleInTheSky = MakeScore(kCastleInTheSkyNotes, 108u, 4u, 88u);

/* RTTTL 文本曲谱常量：任意标准 RTTTL 文本可直接传入 PlayRtttl() 流式播放。 */
inline constexpr char kRtttlTetris[] =
    "Tetris:d=4,o=5,b=160:"
    "e6,8b,8c6,d6,8c6,8b,a,8a,8c6,e6,8d6,8c6,b,8b,8c6,d6,e6,c6,a,2a,8p,"
    "d6,8f6,a6,8g6,8f6,e6,8p,8c6,e6,8d6,8c6,b,8b,8c6,d6,e6,c6,a,2a";

inline constexpr char kRtttlHappyBirthday[] =
    "HappyBday:d=4,o=5,b=140:"
    "8c,8c,d,c,f,2e,8c,8c,d,c,g,2f,8c,8c,c6,a,f,e,d,8a#,8a#,a,f,g,2f";

inline constexpr char kRtttlBadApple[] =
    "BadApple:d=8,o=5,b=138:"
    "d,e,f,g,4a,d6,c6,4a,4d,a,g,f,e,d,e,f,g,4a,g,f,e,d,e,f,e,d,c#,e,"
    "d,e,f,g,4a,d6,c6,4a,4d,a,g,f,e,d,e,f,g,4a,g,f,4e,4f,4g,4a";

} // namespace jf::tunes
