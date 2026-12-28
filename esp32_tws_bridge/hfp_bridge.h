#pragma once
#include <stddef.h>
#include <stdint.h>

// Standing TWS audio interface. A2DP carries the clear music stream.
// Voice chat is off until asked, because the earbuds then switch the speaker
// to the 16 kHz voice link. Earbuds play one speaker path at a time.

bool hfpStart();
void hfpSetPeer(const uint8_t addr[6], bool up);
void hfpSetVoice(bool on);
void hfpPoll();
void hfpSetLoop(bool on);
void hfpSetMusicVolume(int percent);
void hfpSetMicVolume(int percent);

bool hfpReady();
bool hfpVoiceOn();
bool hfpLoopOn();
bool hfpScoActive();
int hfpState();
int hfpRate();
int hfpMicPeak();
void hfpClearPeak();

// Stereo 16-bit at sampleRate becomes mono at the call rate.
void hfpFeedSpeaker(const uint8_t* stereo, size_t bytes, int sampleRate);
// Copies mono 16-bit microphone samples. Returns the byte count.
size_t hfpTakeMic(uint8_t* dst, size_t maxBytes);
