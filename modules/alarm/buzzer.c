#include "bsp_pwm.h"
#include "buzzer.h"
#include "robot_def.h"
#include "buzzer_music.h"
#ifdef GIMBAL_BOARD
#include "remote_control.h"
#endif
#include "bsp_dwt.h"
#include "string.h"

static PWMInstance *buzzer;
static BuzzzerInstance *buzzer_list[BUZZER_DEVICE_CNT] = {0};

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
#ifndef BUZZER_OFFLINE_MIN_PLAY_MS
#define BUZZER_OFFLINE_MIN_PLAY_MS 10000U /* 每次离线触发后至少连续播放 10s */
#endif
#ifndef BUZZER_OFFLINE_START_GRACE_MS
#define BUZZER_OFFLINE_START_GRACE_MS 500U /* 上电等待遥控帧, 避免初始化瞬间误触发 */
#endif

static const uint8_t *music_seq;
static uint16_t music_pos;
static uint8_t music_playing;
static uint8_t music_in_gap;
static uint8_t music_wanted;
static uint16_t music_speed = BUZZER_MUSIC_SPEED;
static uint32_t music_note_end_ms;
static uint32_t music_gap_until_ms;
static uint8_t buzzer_output_on;
#ifdef GIMBAL_BOARD
static uint8_t offline_hold_active;
static uint32_t offline_hold_until_ms;
static uint32_t offline_grace_until_ms;
#endif
static void buzzer_set_tone(uint16_t freq, float duty)
{
    TIM_HandleTypeDef *htim;
    uint32_t timer_hz;
    uint32_t arr;
    uint32_t ccr;

    if (buzzer == 0)
        return;
    htim = buzzer->htim;
    if (htim == 0)
        return;
    if (freq < 1U || duty <= 0.0f)
    {
        __HAL_TIM_SET_COMPARE(htim, buzzer->channel, 0U);
        buzzer_output_on = 0U;
        return;
    }

    /* 以 1MHz 计数时钟计算 ARR/CCR (与 /home/yeht/123 例程一致).
     * 先停通道, 写入预装载值并手动产生 update 事件, 再启动通道:
     * TIM12 的 ARR 预装载默认关闭, 运行中直接改 ARR 在 CNT>新ARR 时
     * 会让计数器跑到 0xFFFF 才产生 update, 音符切换出现几十毫秒的
     * 长脉冲/停顿, 听起来就是蜂鸣器吱吱响而不是旋律. */
    timer_hz = buzzer->tclk / (uint32_t)(htim->Init.Prescaler + 1U);
    if (timer_hz < 1000U)
        timer_hz = 1000000U;
    arr = (timer_hz + (uint32_t)freq / 2U) / (uint32_t)freq;
    if (arr < 1U)
        arr = 1U;
    if (arr > 65535U)
        arr = 65535U;
    ccr = (uint32_t)(duty * (float)(arr + 1U));
    if (ccr > arr)
        ccr = arr;

    PWMStop(buzzer);
    __HAL_TIM_SET_AUTORELOAD(htim, arr);
    __HAL_TIM_SET_COMPARE(htim, buzzer->channel, ccr);
    __HAL_TIM_SET_COUNTER(htim, 0U);
    htim->Instance->EGR = TIM_EGR_UG;
    htim->Instance->SR &= ~TIM_SR_UIF;
    PWMStart(buzzer);
    buzzer_output_on = 1U;
}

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
    duration_ms = ((uint32_t)music_speed * (uint32_t)dur) / 8U;
    if (duration_ms < 10U)
        duration_ms = 10U;
    buzzer_set_tone(freq, (freq > 0U) ? BUZZER_MUSIC_VOLUME : 0.0f);
    music_note_end_ms = now + duration_ms;
    music_in_gap = 0U;
}


/**
 * @brief 蜂鸣器初始化
 *
 */
void BuzzerInit()
{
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
    /* ARR/CCR 预装载: 音符切换时新周期在 update 事件统一生效, 避免
     * 运行中改 ARR 造成长脉冲/卡顿. */
    htim12.Instance->CR1 |= TIM_CR1_ARPE;
    htim12.Instance->CCMR1 |= TIM_CCMR1_OC2PE;
    htim12.Instance->EGR = TIM_EGR_UG;
    htim12.Instance->SR &= ~TIM_SR_UIF;
    PWM_Init_Config_s buzzer_config = {
        .htim = &htim12,
        .channel = TIM_CHANNEL_2,
        .dutyratio = 0,
        .period = 0.001,
    };
    buzzer = PWMRegister(&buzzer_config);
    buzzer_output_on = 0U;
    music_in_gap = 0U;
    music_wanted = 0U;
#ifdef GIMBAL_BOARD
    offline_hold_active = 0U;
    offline_hold_until_ms = 0U;
    offline_grace_until_ms = HAL_GetTick() + BUZZER_OFFLINE_START_GRACE_MS;
#endif
    /* 若上电初始化前已有任务请求过播放, 重建首音符计时. */
    if (music_playing)
    {
        music_pos = 0U;
        buzzer_music_start_note(HAL_GetTick());
    }
    else
    {
        music_seq = 0;
    }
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


void Buzzer_PlayMusicWithSpeed(const uint8_t *music, uint16_t speed)
{
    if (music == 0)
        return;
    music_seq = music;
    music_pos = 0U;
    music_playing = 1U;
    music_in_gap = 0U;
    music_speed = (speed >= 100U) ? speed : BUZZER_MUSIC_SPEED;
    buzzer_music_start_note(HAL_GetTick());
}

void Buzzer_PlayMusic(const uint8_t *music)
{
    Buzzer_PlayMusicWithSpeed(music, BUZZER_MUSIC_SPEED);
}

void Buzzer_StopMusic(void)
{
    buzzer_music_finish();
}

void Buzzer_PlayDefaultMusic(void)
{
#ifdef CHASSIS_BOARD
    /* 底盘板离地音乐: 《KiLLKiSS》(♩=100 -> speed=600ms/四分音符). */
    Buzzer_PlayMusicWithSpeed(BuzzerMusic_Killkiss(), 600U);
#else
    /* 云台板遥控离线音乐: 《春日影》. */
    Buzzer_PlayMusicWithSpeed(BuzzerMusic_Haruhikage(), BUZZER_MUSIC_SPEED);
#endif
}

uint8_t Buzzer_IsMusicPlaying(void)
{
    return music_playing;
}

void Buzzer_SetMusicWanted(uint8_t want_play)
{
    if (want_play)
    {
        music_wanted = 1U;
        if (!music_playing)
            Buzzer_PlayDefaultMusic();
    }
    else
    {
        music_wanted = 0U;
        if (music_playing)
            Buzzer_StopMusic();
    }
}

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
            music_playing = 0U;
            music_seq = 0;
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
    /* 云台板: 遥控器离线时循环播放; 一旦触发离线, 至少连续播放 10s,
     * 防止链路短暂抖动导致音乐刚起几个音符就停, 听起来像蜂鸣器吱吱响. */
    {
        uint8_t offline = RemoteControlIsOnline() ? 0U : 1U;
        uint8_t offline_ready = offline &&
            ((int32_t)(now - offline_grace_until_ms) >= 0) ? 1U : 0U;
        uint8_t play = 0U;

        if (offline_ready)
        {
            if (!offline_hold_active)
            {
                offline_hold_active = 1U;
                offline_hold_until_ms = now + BUZZER_OFFLINE_MIN_PLAY_MS;
            }
            play = 1U;
        }
        else if (offline_hold_active &&
                 (int32_t)(now - offline_hold_until_ms) < 0)
        {
            play = 1U;
        }

        if (!play)
            offline_hold_active = 0U;
        Buzzer_SetMusicWanted(play);
    }
#else
    if (music_wanted && !music_playing)
        Buzzer_PlayDefaultMusic();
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

    if (buzzer_output_on)
        buzzer_set_tone(0U, 0.0f);
}
