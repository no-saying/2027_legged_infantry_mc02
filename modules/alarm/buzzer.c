#include "bsp_pwm.h"
#include "buzzer.h"
#include "robot_def.h"
#ifdef GIMBAL_BOARD
#include "buzzer_music.h"
#endif
#include "bsp_dwt.h"
#include "string.h"

static PWMInstance *buzzer;
static BuzzzerInstance *buzzer_list[BUZZER_DEVICE_CNT] = {0};

#ifdef GIMBAL_BOARD
/* ---- 蜂鸣器音乐 (沿用 /home/yeht/123 例程的曲速/音量约定) ---- */
#ifndef BUZZER_MUSIC_SPEED
#define BUZZER_MUSIC_SPEED 500U   /* 时值单位 1/8 拍: 500/8 = 62.5 ms */
#endif
#ifndef BUZZER_MUSIC_VOLUME
#define BUZZER_MUSIC_VOLUME 0.25f /* PWM 占空比 0~1 */
#endif
#ifndef BUZZER_MUSIC_GAP_MS
#define BUZZER_MUSIC_GAP_MS 5U    /* 音符间静音, 100Hz 任务下实际约 10ms */
#endif
#ifndef BUZZER_MUSIC_AUTOPLAY
#define BUZZER_MUSIC_AUTOPLAY 1   /* 上电/遥控离线直接播放一次 */
#endif
#define BUZZER_MUSIC_AUTOPLAY_DELAY_MS 500U

static const uint8_t *music_seq;
static uint16_t music_pos;
static uint8_t music_playing;
static uint8_t music_in_gap;
static uint8_t music_autoplay_pending;
static uint32_t music_note_end_ms;
static uint32_t music_gap_until_ms;
static uint32_t music_autoplay_at_ms;
static uint8_t buzzer_output_on;

#else
/* 底盘板不编译/不响应蜂鸣器音乐功能, 只保留警报蜂鸣器. */
#define BUZZER_MUSIC_AUTOPLAY 0
static uint8_t buzzer_output_on;
#endif
static void buzzer_set_tone(uint16_t freq, float duty)
{
    if (buzzer == 0)
        return;
    if (freq < 1U || duty <= 0.0f)
    {
        PWMSetDutyRatio(buzzer, 0.0f);
        buzzer_output_on = 0U;
        return;
    }
    PWMSetPeriod(buzzer, 1.0f / (float)freq);
    PWMSetDutyRatio(buzzer, duty);
    buzzer_output_on = 1U;
}

#ifdef GIMBAL_BOARD
static void buzzer_music_finish(void)
{
    music_playing = 0U;
    music_in_gap = 0U;
    music_seq = 0;
    music_pos = 0U;
    buzzer_set_tone(0U, 0.0f);
}

static void buzzer_music_start_note(uint32_t now)
{
    uint8_t note, dur;
    uint16_t freq;
    uint32_t duration_ms;

    if (!music_playing || music_seq == 0)
        return;
    if (music_seq[music_pos] == 0xFFU)
    {
        buzzer_music_finish();
        return;
    }
    note = music_seq[music_pos++];
    dur = music_seq[music_pos++];
    freq = BuzzerMusic_NoteFrequency(note);
    duration_ms = ((uint32_t)BUZZER_MUSIC_SPEED * (uint32_t)dur) / 8U;
    if (duration_ms < 10U)
        duration_ms = 10U;
    buzzer_set_tone(freq, (freq > 0U) ? BUZZER_MUSIC_VOLUME : 0.0f);
    music_note_end_ms = now + duration_ms;
    music_in_gap = 0U;
}

#endif

/**
 * @brief 蜂鸣器初始化
 *
 */
void BuzzerInit()
{
#ifdef GIMBAL_BOARD
    /* TIM12 当前预分频 24 得到 10MHz 计数时钟; 改为 1MHz 以覆盖
     * 全音域 A0~C8 (28Hz 对应 ARR=35714, 仍在 16 位内). */
    {
        uint32_t timer_clk = HAL_RCC_GetPCLK1Freq() * 2U; /* APB1 定时器倍频 */
        uint32_t psc = timer_clk / 1000000U;
        if (psc >= 2U && psc <= 65536U)
        {
            htim12.Init.Prescaler = psc - 1U;
            __HAL_TIM_SET_PRESCALER(&htim12, psc - 1U);
        }
    }
#endif
    PWM_Init_Config_s buzzer_config = {
        .htim = &htim12,
        .channel = TIM_CHANNEL_2,
        .dutyratio = 0,
        .period = 0.001,
    };
    buzzer = PWMRegister(&buzzer_config);
    buzzer_output_on = 0U;
#ifdef GIMBAL_BOARD
    music_in_gap = 0U;
    music_autoplay_pending = 0U;
    /* 若上电初始化前已有任务请求过播放, 重建首音符计时; 否则按宏安排自动播放. */
    if (music_playing)
    {
        music_pos = 0U;
        buzzer_music_start_note(HAL_GetTick());
    }
    else
    {
        music_seq = 0;
#if BUZZER_MUSIC_AUTOPLAY
        music_autoplay_pending = 1U;
        music_autoplay_at_ms = HAL_GetTick() + BUZZER_MUSIC_AUTOPLAY_DELAY_MS;
#endif
    }
#endif
}

BuzzzerInstance *BuzzerRegister(Buzzer_config_s *config)
{
    if (config->alarm_level >= BUZZER_DEVICE_CNT) // 超过最大实例数,考虑增加或查看是否有内存泄漏
        while (1)
            ;
    BuzzzerInstance *buzzer_temp = (BuzzzerInstance *)malloc(sizeof(BuzzzerInstance));
    memset(buzzer_temp, 0, sizeof(BuzzzerInstance));

    buzzer_temp->alarm_level = config->alarm_level;
    buzzer_temp->loudness = config->loudness;
    buzzer_temp->octave = config->octave;
    buzzer_temp->alarm_state = ALARM_OFF;

    buzzer_list[config->alarm_level] = buzzer_temp;
    return buzzer_temp;
}

void AlarmSetStatus(BuzzzerInstance *buzzer, AlarmState_e state)
{
    if (buzzer != 0)
        buzzer->alarm_state = state;
}

#ifdef GIMBAL_BOARD
void Buzzer_PlayMusic(const uint8_t *music)
{
    if (music == 0)
        return;
    music_seq = music;
    music_pos = 0U;
    music_playing = 1U;
    music_in_gap = 0U;
    music_autoplay_pending = 0U;
    buzzer_music_start_note(HAL_GetTick());
}

void Buzzer_StopMusic(void)
{
    buzzer_music_finish();
}

void Buzzer_PlayDefaultMusic(void)
{
    Buzzer_PlayMusic(BuzzerMusic_Haruhikage());
}

uint8_t Buzzer_IsMusicPlaying(void)
{
    return music_playing;
}
#else
void Buzzer_PlayMusic(const uint8_t *music) { (void)music; }
void Buzzer_StopMusic(void) {}
void Buzzer_PlayDefaultMusic(void) {}
uint8_t Buzzer_IsMusicPlaying(void) { return 0U; }
#endif

void BuzzerTask()
{
    BuzzzerInstance *buzz;
    uint32_t now = HAL_GetTick();
    size_t i;

    if (buzzer == 0)
        return;

    /* 警报优先: 任一注册实例处于 ALARM_ON 时压过音乐. */
    for (i = 0; i < BUZZER_DEVICE_CNT; ++i)
    {
        buzz = buzzer_list[i];
        if (buzz == 0)
            continue;
        if (buzz->alarm_state != ALARM_OFF)
        {
#ifdef GIMBAL_BOARD
            music_playing = 0U;
            music_seq = 0;
#endif
            if (buzz->loudness <= 0.0f)
            {
                buzzer_set_tone(0U, 0.0f);
                return;
            }
            switch (buzz->octave)
            {
            case OCTAVE_1: buzzer_set_tone(DoFreq, buzz->loudness); break;
            case OCTAVE_2: buzzer_set_tone(ReFreq, buzz->loudness); break;
            case OCTAVE_3: buzzer_set_tone(MiFreq, buzz->loudness); break;
            case OCTAVE_4: buzzer_set_tone(FaFreq, buzz->loudness); break;
            case OCTAVE_5: buzzer_set_tone(SoFreq, buzz->loudness); break;
            case OCTAVE_6: buzzer_set_tone(LaFreq, buzz->loudness); break;
            case OCTAVE_7: buzzer_set_tone(SiFreq, buzz->loudness); break;
            default: break;
            }
            return;
        }
    }

#ifdef GIMBAL_BOARD
#if BUZZER_MUSIC_AUTOPLAY
    if (!music_playing && music_autoplay_pending &&
        (int32_t)(now - music_autoplay_at_ms) >= 0)
    {
        music_autoplay_pending = 0U;
        Buzzer_PlayDefaultMusic();
        now = HAL_GetTick();
    }
#endif

    if (music_playing)
    {
        if (music_in_gap)
        {
            if ((int32_t)(now - music_gap_until_ms) >= 0)
                buzzer_music_start_note(now);
        }
        else if ((int32_t)(now - music_note_end_ms) >= 0)
        {
            buzzer_set_tone(0U, 0.0f);
            if (music_seq != 0 && music_seq[music_pos] == 0xFFU)
            {
                buzzer_music_finish();
            }
            else
            {
                music_in_gap = 1U;
                music_gap_until_ms = now + BUZZER_MUSIC_GAP_MS;
            }
        }
        return;
    }
#else
    (void)now;
#endif

    if (buzzer_output_on)
        buzzer_set_tone(0U, 0.0f);
}
