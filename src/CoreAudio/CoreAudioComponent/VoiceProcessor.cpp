// Copyright (C) 2026 Lubos Dolezel

#include "VoiceProcessor.h"

#include <speex/speex_echo.h>
#include <speex/speex_preprocess.h>
#include <speex/speex_resampler.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
static_assert(ATOMIC_INT_LOCK_FREE == 2 && ATOMIC_BOOL_LOCK_FREE == 2,
	"Audio callbacks require lock-free queue indices and controls");
static_assert(std::numeric_limits<unsigned>::digits >= 32, "Queue indices need 32 bits");

constexpr unsigned maxChannels = 8;
constexpr unsigned maxBlock = 160;
constexpr unsigned chunkFrames = 128;
constexpr unsigned maxConverted = 2 * chunkFrames;
constexpr unsigned wetCapacity = 4096;
// GUESS: Keep about two seconds of reference at 16 kHz to absorb unequal callback sizes.
constexpr unsigned referenceCapacity = 32768;

// GUESS: 10 ms blocks at up to 16 kHz retain speech bandwidth and leave time for overlap-add.
constexpr unsigned blocksPerSecond = 100;
constexpr unsigned maxDeviceRate = 192000;
constexpr unsigned maxDeviceBlock = maxDeviceRate / blocksPerSecond + 1;
// GUESS: 25 ms for the filters and one block of waiting for sound that the speaker is only given later.
constexpr double latencySeconds = 0.035;
constexpr unsigned maxLatency = maxDeviceRate / 1000 * 35;
// GUESS: A 240 ms echo filter leaves room for the early start and a 200 ms room path.
constexpr unsigned tailBlocks = 24;
// Lead the microphone even if the device's estimate of the speaker time is late.
constexpr double earlyEcho = 0.003;
constexpr double clockSlew = 0.0005;
constexpr double tailSeconds = double(tailBlocks) / blocksPerSecond;
// GUESS: Voice quality resampling leaves space for both filter delays in the latency budget.
constexpr int resamplerQuality = SPEEX_RESAMPLER_QUALITY_VOIP;
// GUESS: A 5 ms smooth cross-fade keeps control changes from stepping the output.
constexpr double fadeSeconds = 0.005;
// GUESS: Half-scale PCM leaves headroom for the linear canceller.
constexpr float pcmScale = 16384.0f;

template<class T>
bool isFinite(T value)
{
	return value >= std::numeric_limits<T>::lowest() && value <= std::numeric_limits<T>::max();
}

double magnitude(double value)
{
	return std::max(value, -value);
}

float finiteSample(float sample)
{
	return isFinite(sample) ? sample : 0.0f;
}

float boundedSample(float sample)
{
	return std::clamp(finiteSample(sample), -1.0f, 1.0f);
}

spx_int16_t pcm(float sample)
{
	const double scaled = pcmScale * boundedSample(sample);
	return static_cast<spx_int16_t>(scaled + (scaled < 0.0 ? -0.5 : 0.5));
}

VoiceProcessor::Format checked(VoiceProcessor::Format format)
{
	if (!isFinite(format.sampleRate) || format.sampleRate < 8000
		|| format.sampleRate > 192000 || format.channels < 1 || format.channels > maxChannels)
		throw std::invalid_argument("Unsupported voice processing format");
	return format;
}

// GUESS: Round the library ratio to whole Hz and use the exact device rate for timestamps.
unsigned libraryRate(double rate)
{
	return static_cast<unsigned>(rate + 0.5);
}

using Resampler = std::unique_ptr<SpeexResamplerState, decltype(&speex_resampler_destroy)>;
using Echo = std::unique_ptr<SpeexEchoState, decltype(&speex_echo_state_destroy)>;
using Preprocess = std::unique_ptr<SpeexPreprocessState, decltype(&speex_preprocess_state_destroy)>;

Resampler makeResampler(unsigned channels, unsigned from, unsigned to)
{
	Resampler state(nullptr, speex_resampler_destroy);
	if (from != to)
	{
		state.reset(speex_resampler_init(channels, from, to, resamplerQuality, nullptr));
		if (!state)
			throw std::bad_alloc();
	}
	return state;
}

unsigned inputDelay(const Resampler& state)
{
	return state ? speex_resampler_get_input_latency(state.get()) : 0;
}

unsigned convert(const Resampler& state, unsigned channels, const float* input, unsigned count,
	float* output, unsigned capacity)
{
	if (!state)
	{
		std::copy_n(input, count * channels, output);
		return count;
	}

	// Each output buffer fits the largest possible result of its input chunk.
	spx_uint32_t in = count;
	spx_uint32_t out = capacity;
	speex_resampler_process_interleaved_float(state.get(), input, &in, output, &out);
	return out;
}

void preprocessOption(const Preprocess& state, int option, spx_int32_t value)
{
	speex_preprocess_ctl(state.get(), option, &value);
}

struct MicrophoneChannel
{
	Echo echo{nullptr, speex_echo_state_destroy};
	Preprocess plain{nullptr, speex_preprocess_state_destroy};
	Preprocess automatic{nullptr, speex_preprocess_state_destroy};

	void initialize(int rate, int block)
	{
		echo.reset(speex_echo_state_init(block, block * tailBlocks));
		plain.reset(speex_preprocess_state_init(block, rate));
		automatic.reset(speex_preprocess_state_init(block, rate));
		if (!echo || !plain || !automatic)
			throw std::bad_alloc();

		spx_int32_t samplingRate = rate;
		speex_echo_ctl(echo.get(), SPEEX_ECHO_SET_SAMPLING_RATE, &samplingRate);
		for (const auto* preprocess : {&plain, &automatic})
		{
			// GUESS: Suppress stationary noise and keep residual suppression modest in speech.
			preprocessOption(*preprocess, SPEEX_PREPROCESS_SET_NOISE_SUPPRESS, -20);
			preprocessOption(*preprocess, SPEEX_PREPROCESS_SET_ECHO_SUPPRESS, -35);
			preprocessOption(*preprocess, SPEEX_PREPROCESS_SET_ECHO_SUPPRESS_ACTIVE, -12);
		}
		preprocessOption(automatic, SPEEX_PREPROCESS_SET_AGC, 1);
		preprocessOption(automatic, SPEEX_PREPROCESS_SET_AGC_MAX_GAIN, 12);
	}

	void connectEcho(bool active)
	{
		speex_preprocess_ctl(plain.get(), SPEEX_PREPROCESS_SET_ECHO_STATE, active ? echo.get() : nullptr);
		speex_preprocess_ctl(automatic.get(), SPEEX_PREPROCESS_SET_ECHO_STATE, active ? echo.get() : nullptr);
	}
};

// Keep frame continuity independent of corrections to a host clock estimate.
class SampleClock
{
public:
	struct Update
	{
		double gap = 0.0;
		bool restart = false;
		bool recheck = false;
	};

	Update observe(double stamp, double position, double sample, double rate)
	{
		const double elapsed = position - lastPosition;
		const double hostGap = started && isFinite(stamp) && isFinite(lastStamp)
			? stamp - lastStamp - elapsed : 0.0;
		double gap = 0.0;
		if (started && isFinite(sample) && isFinite(lastSample))
			gap = (sample - lastSample) / rate - elapsed;
		else if (magnitude(hostGap) > tailSeconds || (clean >= 4 && magnitude(hostGap) > 0.012))
			gap = hostGap;

		if (magnitude(gap) < 0.5 / rate)
			gap = 0.0;
		const bool restart = magnitude(gap) >= tailSeconds;
		if (gap != 0.0)
		{
			valid = 0;
		}
		if ((!started || restart) && isFinite(stamp))
		{
			anchorTime = stamp;
			firstPosition = position;
			drift = 0.0;
			scale = 1.0;
			valid = 0;
			clean = 0;
			noisy = false;
			stableRate = 0.0;
			stableTime = 0.0;
			started = true;
		}
		else
			anchorTime = at(position) + gap;
		anchor = position;

		if (started && isFinite(stamp) && !restart)
		{
			const double error = stamp - anchorTime;
			const double rateError = elapsed > 0.0 && isFinite(lastStamp)
				? (stamp - lastStamp - gap - elapsed) / elapsed : 0.0;
			clean = magnitude(rateError) <= 0.00055 ? std::min(clean + 1, 8u) : 0;
			const bool starting = position - firstPosition < 0.5;
			if (isFinite(sample) && isFinite(lastSample))
			{
				// A frame clock does not change phase when a latency estimate changes.
				if (!isFinite(lastStamp) || magnitude(rateError) > 0.00055
					|| magnitude(rateError - stableRate) > 0.000035)
				{
					stableRate = rateError;
					stableTime = 0.0;
				}
				else
					stableTime += elapsed;
				if (stableTime > 0.18)
					drift += (rateError - drift) * std::min(1.0, elapsed / 0.25);
				scale = 1.0 + drift;
				noisy |= magnitude(error) > 0.016;
				if (starting && clean < 4 && !noisy)
				{
					offsets[next++ % offsets.size()] = stamp - position;
					valid = std::min<unsigned>(valid + 1, offsets.size());
					const double recent = position + medianOffset(65) - anchorTime;
					if (magnitude(recent) > 0.0002)
						anchorTime += recent;
				}
			}
			else if (clean >= 4)
			{
				drift += (rateError - drift) * std::min(1.0, elapsed / 0.15);
				// Changes in the host offset alone carry no information about the sample rate.
				scale = 1.0 + drift + (magnitude(error) < 0.002
					? std::clamp(error / 2.0, -0.00025, 0.00025) : 0.0);
			}
			else
			{
				offsets[next++ % offsets.size()] = stamp - position;
				valid = std::min<unsigned>(valid + 1, offsets.size());
				noisy |= magnitude(error) > 0.016;
				if (!noisy)
				{
					const double recent = position + medianOffset(65) - anchorTime;
					if (starting && magnitude(recent) > 0.0002)
						anchorTime += recent;
					const double phase = position + medianOffset(valid) - anchorTime;
					drift = std::clamp(drift + phase * elapsed / 400.0, -clockSlew, clockSlew);
					scale = 1.0 + std::clamp(drift + phase / 10.0, -clockSlew, clockSlew);
				}
			}
		}

		lastPosition = position;
		lastSample = sample;
		lastStamp = stamp;
		return {gap, restart, magnitude(hostGap - gap) > 0.012};
	}

	double at(double position) const { return anchorTime + (position - anchor) * scale; }
	double interval(double nominal) const { return nominal * scale; }
	bool uncertain() const { return noisy; }

private:
	double medianOffset(unsigned count) const
	{
		count = std::min(count, valid);
		std::array<double, 257> sorted;
		for (unsigned i = 0; i < count; ++i)
			sorted[i] = offsets[(next - 1 - i) % offsets.size()];
		std::nth_element(sorted.begin(), sorted.begin() + count / 2, sorted.begin() + count);
		return sorted[count / 2];
	}

	bool started = false;
	unsigned clean = 0;
	unsigned next = 0;
	unsigned valid = 0;
	bool noisy = false;
	std::array<double, 257> offsets{};
	double scale = 1.0;
	double drift = 0.0;
	double stableRate = 0.0;
	double stableTime = 0.0;
	double firstPosition = 0.0;
	double lastPosition = 0.0;
	double lastSample = std::numeric_limits<double>::quiet_NaN();
	double lastStamp = std::numeric_limits<double>::quiet_NaN();
	double anchor = 0.0;
	double anchorTime = 0.0;
};

struct ReferenceSample
{
	double time;
	float value;
	bool restart;
	bool recheck;
};

class ReferenceQueue
{
public:
	bool push(const float* block, unsigned count, double time, double step, bool restart, bool recheck)
	{
		const unsigned end = written.load(std::memory_order_relaxed);
		// Acquire before reusing a slot the consumer has finished copying.
		const unsigned free = referenceCapacity - (end - read.load(std::memory_order_acquire));
		// GUESS: Drop new reference on overflow so the consumer owns unread slots.
		const unsigned accepted = std::min(count, free);
		for (unsigned i = 0; i < accepted; ++i)
			slots[(end + i) % referenceCapacity] = {time + i * step, block[i], restart && i == 0, recheck && i == 0};
		// Publish only after the referenced sample and its time have both been stored.
		written.store(end + accepted, std::memory_order_release);
		return accepted != 0;
	}

	template<class Consume>
	void drain(Consume consume)
	{
		auto next = read.load(std::memory_order_relaxed);
		// Acquire the published samples. A snapshot bounds the work per drain.
		const auto end = written.load(std::memory_order_acquire);
		for (; next != end; ++next)
			consume(slots[next % referenceCapacity]);
		// Release the slots for reuse once they have all been copied.
		read.store(next, std::memory_order_release);
	}

private:
	// Relaxed loads above read cursors written only by the calling thread.
	std::atomic<unsigned> written{0};
	std::atomic<unsigned> read{0};
	std::array<ReferenceSample, referenceCapacity> slots{};
};

class ReferenceHistory
{
public:
	void append(ReferenceSample sample)
	{
		recheck |= sample.recheck;
		if (first != end)
		{
			const double distance = sample.time - at(end - 1).time;
			if (sample.restart && distance <= 0.0)
				first = end;
			else if (distance <= 0.0)
				return;
			sample.restart |= distance > tailSeconds;
			recheck |= distance > 0.012 || sample.restart;
		}
		if (sample.restart)
			restartAt = sample.time;
		if (end - first == referenceCapacity)
			++first;
		slots[end++ % referenceCapacity] = sample;
	}

	bool takeRestart()
	{
		const bool restart = crossedRestart;
		crossedRestart = false;
		return restart;
	}

	bool takeRecheck()
	{
		const bool needed = recheck;
		recheck = false;
		return needed;
	}

	float sample(double time, double period)
	{
		if (time >= restartAt)
		{
			crossedRestart = true;
			restartAt = std::numeric_limits<double>::max();
		}
		return sampleAt(time, period, cursor);
	}

	float probe(double time, double period, unsigned& position) const
	{
		return sampleAt(time, period, position);
	}

private:
	float sampleAt(double time, double period, unsigned& cursor) const
	{
		if (first == end || at(first).time > time)
			return 0.0f;
		if (cursor - first >= end - first || at(cursor).time > time)
		{
			// A capture overlap can revisit reference that is still in the ring.
			unsigned low = 0, high = end - first;
			while (high - low > 1)
			{
				const unsigned middle = low + (high - low) / 2;
				if (at(first + middle).time <= time)
					low = middle;
				else
					high = middle;
			}
			cursor = first + low;
		}
		while (end - cursor > 1 && at(cursor + 1).time <= time)
			++cursor;
		const unsigned left = cursor;
		const auto a = at(left);
		if (end - left < 2)
			return (time - a.time < period * 0.01) ? a.value : 0.0f;

		const auto b = at(left + 1);
		// GUESS: Interpolate sub-sample clock drift, but never interpolate across lost data.
		if (b.time - a.time > 1.5 * period)
			return (time - a.time < period * 0.01) ? a.value : 0.0f;
		const float t = static_cast<float>((time - a.time) / (b.time - a.time));
		if (left == first || end - left < 3)
			return a.value + t * (b.value - a.value);
		const auto before = at(left - 1);
		const auto after = at(left + 2);
		if (a.time - before.time > 1.5 * period || after.time - b.time > 1.5 * period)
			return a.value + t * (b.value - a.value);
		const float m0 = 0.5f * (b.value - before.value);
		const float m1 = 0.5f * (after.value - a.value);
		const float d = b.value - a.value;
		return a.value + t * (m0 + t * ((3.0f * d - 2.0f * m0 - m1) + t * (m0 + m1 - 2.0f * d)));
	}

	const ReferenceSample& at(unsigned index) const { return slots[index % referenceCapacity]; }

	std::array<ReferenceSample, referenceCapacity> slots{};
	unsigned first = 0;
	unsigned end = 0;
	unsigned cursor = 0;
	bool crossedRestart = false;
	bool recheck = false;
	double restartAt = std::numeric_limits<double>::max();
};

float advanceMix(float current, bool enabled, float step)
{
	return enabled ? std::min(1.0f, current + step) : std::max(0.0f, current - step);
}

float fadeWeight(float position)
{
	return position * position * (3.0f - 2.0f * position);
}

float mix(float a, float b, float amount)
{
	if (amount == 0.0f)
		return a;
	if (amount == 1.0f)
		return b;
	return a + amount * (b - a);
}
}

struct VoiceProcessor::State
{
	struct CaptureFrame
	{
		double time = 0.0;
		int gap = 0;
		bool restart = false;
	};

	const Format microphone;
	const Format speaker;
	const unsigned micRate;
	const unsigned speakerRate;
	const unsigned channels;
	const unsigned processingRate;
	const unsigned block;
	const Resampler fromMic;
	const Resampler fromSpeaker;
	const Resampler toMic;
	const size_t latency;
	const size_t wetStart;
	const float fadeStep;

	// GUESS: Average the speaker channels and give each microphone its own echo/noise model.
	std::array<MicrophoneChannel, maxChannels> microphones;
	std::atomic<bool> bypass{false};
	std::atomic<bool> gain{true};
	ReferenceQueue reference;

	SampleClock speakerClock;
	uint64_t speakerFrames = 0;
	uint64_t referenceFrames = 0;
	double speakerSegment = 0.0;
	bool speakerRestart = false;
	bool speakerRecheck = false;

	ReferenceHistory history;
	SampleClock micClock;
	uint64_t micFrames = 0;
	uint64_t processedFrames = 0;
	uint64_t writtenWet = 0;
	unsigned filled = 0;
	unsigned tail = 0;
	float dryMix = 0.0f;
	float gainMix = 1.0f;
	std::array<float, maxLatency * maxChannels> dry{};
	std::array<float, wetCapacity * 2 * maxChannels> wet{};
	std::array<spx_int16_t, maxBlock> far{};
	std::array<CaptureFrame, maxBlock> nearTime{};
	std::array<CaptureFrame, maxBlock> incomingTime{};
	bool realign = false;
	int pendingGap = 0;
	bool pendingRestart = false;
	uint64_t nextNear = 0;
	uint64_t lastGap = std::numeric_limits<uint64_t>::max();
	int gapFrames = 0;
	std::array<std::array<spx_int16_t, 2 * maxBlock>, maxChannels> cancelled{};
	unsigned recheckBlocks = 0;
	uint64_t protectThroughWet = 0;
	double referenceLead = earlyEcho;
	double leadTime = 0.0;
	double leadRate = 0.0;
	double workingLag = std::numeric_limits<double>::quiet_NaN();
	double pendingShift = 0.0;
	double pendingShiftTime = 0.0;
	struct Match
	{
		double time = 0.0;
		double offset = 0.0;
	};
	std::array<Match, 10> matches{};
	unsigned matchNext = 0;
	unsigned matchCount = 0;
	unsigned probeCountdown = 0;
	unsigned probeNext = 0;
	static constexpr unsigned probeStride = 4;
	static constexpr unsigned probeBlocks = 4;
	struct Probe
	{
		double time = 0.0;
		std::array<float, maxBlock / probeStride> samples{};
	};
	std::array<Probe, probeBlocks> probes{};
	// The block that is processed next, and the one after it that is being filled
	std::array<std::array<spx_int16_t, maxBlock>, maxChannels> near{};
	std::array<std::array<spx_int16_t, maxBlock>, maxChannels> incoming{};
	std::array<float, maxBlock * 2 * maxChannels> processed{};
	std::array<float, maxDeviceBlock * 2 * maxChannels> output{};

	State(Format microphoneFormat, Format speakerFormat)
		: microphone(checked(microphoneFormat)), speaker(checked(speakerFormat)),
		  micRate(libraryRate(microphone.sampleRate)), speakerRate(libraryRate(speaker.sampleRate)),
		  channels(microphone.channels), processingRate(microphone.sampleRate == 8000 ? 8000 : 16000),
		  block(processingRate / blocksPerSecond),
		  fromMic(makeResampler(channels, micRate, processingRate)),
		  fromSpeaker(makeResampler(1, speakerRate, processingRate)),
		  toMic(makeResampler(2 * channels, processingRate, micRate)),
		  latency(static_cast<size_t>(microphone.sampleRate * latencySeconds)),
		  // Reserve the remaining delay for collecting and scheduling a full block.
		  wetStart(latency - static_cast<size_t>(0.5 + inputDelay(fromMic)
			  + (block + inputDelay(toMic)) * (double(micRate) / processingRate))),
		  fadeStep(static_cast<float>(1.0 / (fadeSeconds * microphone.sampleRate)))
	{
		for (unsigned channel = 0; channel < channels; ++channel)
			microphones[channel].initialize(processingRate, block);
	}

	void playback(const float* samples, size_t frames, double stamp, double sampleTime)
	{
		const double position = speakerFrames / speaker.sampleRate;
		const auto update = speakerClock.observe(stamp, position, sampleTime, speaker.sampleRate);
		speakerRecheck |= update.recheck || update.gap != 0.0;
		if (update.gap != 0.0)
		{
			speakerRestart |= update.restart;
			speakerSegment = position;
			referenceFrames = 0;
			if (fromSpeaker)
				speex_resampler_reset_mem(fromSpeaker.get());
		}

		const double sampleStep = double(speakerRate) / (processingRate * speaker.sampleRate);
		const double step = speakerClock.interval(sampleStep);
		std::array<float, chunkFrames> mono;
		std::array<float, maxConverted> converted;
		for (size_t offset = 0; offset < frames;)
		{
			const unsigned count = std::min<size_t>(chunkFrames, frames - offset);
			for (unsigned i = 0; i < count; ++i)
			{
				float sum = 0.0f;
				for (unsigned channel = 0; channel < speaker.channels; ++channel)
					sum += boundedSample(samples[(offset + i) * speaker.channels + channel]);
				mono[i] = sum / speaker.channels;
			}

			const unsigned produced = convert(fromSpeaker, 1, mono.data(), count, converted.data(), maxConverted);
			const double first = speakerSegment + referenceFrames * sampleStep
				- inputDelay(fromSpeaker) / speaker.sampleRate;
			if (reference.push(converted.data(), produced, speakerClock.at(first), step, speakerRestart, speakerRecheck))
			{
				speakerRestart = false;
				speakerRecheck = false;
			}
			referenceFrames += produced;
			offset += count;
		}
		speakerFrames += frames;
	}

	double leadAt(double time) const
	{
		return referenceLead + (time - leadTime) * leadRate;
	}

	// Search an older microphone block, so there is time for late playback callbacks.
	void align()
	{
		auto& probe = probes[probeNext];
		if (history.takeRecheck())
			recheckBlocks = 2 * blocksPerSecond;
		const bool noisy = micClock.uncertain();
		const bool uncertain = recheckBlocks != 0 || noisy;
		if (recheckBlocks != 0)
			--recheckBlocks;
		if (probeCountdown == 0 && probe.time != 0.0)
		{
			probeCountdown = 12;
			if (probeMatch(probe, uncertain, noisy))
				recheckBlocks = 0;
		}
		if (probeCountdown != 0)
			--probeCountdown;
		probe.time = nearTime[0].time;
		for (unsigned i = 0; i < block / probeStride; ++i)
			probe.samples[i] = near[0][i * probeStride] / pcmScale;
		probeNext = (probeNext + 1) % probes.size();
	}

	bool probeMatch(const Probe& probe, bool uncertain, bool noisy)
	{
		const unsigned size = block / probeStride;
		const double period = 1.0 / processingRate;
		const double step = probeStride * period;
		// A clock error can place the echo on either side of the guessed playback time.
		const unsigned radius = processingRate * 9 / (100 * probeStride);
		const unsigned count = 2 * radius + size;
		double energy = 0.0;
		for (unsigned i = 0; i < size; ++i)
			energy += probe.samples[i] * probe.samples[i];
		if (energy <= 4e-6 * size)
			return false;

		std::array<float, maxBlock / probeStride + 2 * (16000 * 9 / (100 * probeStride))> signal;
		unsigned cursor = 0;
		const double start = probe.time - radius * step;
		for (unsigned i = 0; i < count; ++i)
			signal[i] = history.probe(start + i * step, period, cursor);
		const auto score = [&](unsigned offset) {
			double cross = 0.0, power = 0.0;
			for (unsigned i = 0; i < size; ++i)
			{
				const float value = signal[offset + i];
				cross += value * probe.samples[i];
				power += value * value;
			}
			return power > 1e-6 * size ? cross * cross / (power * energy) : 0.0;
		};

		double best = 0.0;
		unsigned match = 0;
		for (unsigned i = 0; i <= count - size; ++i)
		{
			const double value = score(i);
			if (value > best)
			{
				best = value;
				match = i;
			}
		}
		if (best <= 0.40 || match == 0 || match == 2 * radius)
			return false;

		double offset = (int(match) - int(radius)) * step;
		{
			// Check between the coarse points before deciding whether the match is reliable.
			const double coarse = offset;
			for (int i = -4; i <= 4; ++i)
			{
				const double candidate = coarse + i * (period / 2);
				double cross = 0.0, power = 0.0;
				for (unsigned j = 0; j < size; ++j)
				{
					const float value = history.probe(probe.time + candidate + j * step, period, cursor);
					cross += value * probe.samples[j];
					power += value * value;
				}
				const double value = power > 1e-6 * size ? cross * cross / (power * energy) : 0.0;
				if (value > best)
				{
					best = value;
					offset = candidate;
				}
			}
		}
		if (best <= 0.81)
			return false;
		const double lag = leadAt(probe.time) - offset;
		const double now = nearTime[0].time;
		const bool outside = lag < 0.001 || (uncertain && lag > 0.008);
		if (!isFinite(workingLag))
			workingLag = outside ? earlyEcho : lag;

		const double shift = workingLag - lag;
		const bool moved = magnitude(shift) > 0.0012;
		const bool confirmed = moved && probe.time - pendingShiftTime < 0.45
			&& magnitude(shift - pendingShift) < 0.00045;
		pendingShift = moved ? shift : 0.0;
		pendingShiftTime = probe.time;
		if (outside || confirmed)
		{
			// Return a moved echo to its learned delay. Discard the model when it no longer has a usable path.
			const bool reset = lag < 0.001 || magnitude(shift) > 0.015;
			if (outside && !confirmed)
				workingLag = earlyEcho;
			referenceLead = offset + workingLag;
			leadTime = now;
			if (reset)
				leadRate = 0.0;
			matchCount = 0;
			pendingShift = 0.0;
			realign |= reset;
			return true;
		}
		if (noisy)
			trackSignalRate(probe.time, offset, now);
		return false;
	}

	// Measure relative rate over several independent correlation windows.
	void trackSignalRate(double time, double offset, double now)
	{
		const auto previous = matches[(matchNext + matches.size() - 1) % matches.size()];
		if (matchCount != 0 && (time <= previous.time
			|| magnitude(offset - previous.offset) > 0.0007 + (time - previous.time) * clockSlew))
			matchCount = 0;
		matches[matchNext] = {time, offset};
		matchNext = (matchNext + 1) % matches.size();
		matchCount = std::min<unsigned>(matchCount + 1, matches.size());
		if (matchCount < matches.size())
			return;

		const auto first = matches[matchNext];
		const double span = time - first.time;
		double x = 0.0, y = 0.0, square = 0.0, cross = 0.0;
		for (const auto& match : matches)
		{
			const double t = (match.time - first.time) / span;
			x += t;
			y += match.offset;
			square += t * t;
			cross += t * match.offset;
		}
		const double rate = (cross - x * y / matchCount) / ((square - x * x / matchCount) * span);
		const double target = magnitude(rate) > 0.00005 ? std::clamp(rate, -clockSlew, clockSlew) : 0.0;
		referenceLead = leadAt(now);
		leadTime = now;
		leadRate += (target - leadRate) * std::clamp(time - previous.time, 0.0, 0.25);
	}

	// Give the canceller a continuous microphone timeline while keeping wet output indexed by delivered frames.
	void cancelUntil(uint64_t base)
	{
		const double period = 1.0 / processingRate;
		while (nextNear < base + block)
		{
			std::array<std::array<spx_int16_t, maxBlock>, maxChannels> input{};
			std::array<uint64_t, maxBlock> destination;
			unsigned filledBlock = 0;
			bool restart = realign;
			realign = false;
			while (filledBlock < block && nextNear < base + 2 * block)
			{
				const unsigned offset = nextNear - base;
				const bool lookAhead = offset >= block;
				const unsigned index = lookAhead ? offset - block : offset;
				const auto& frame = (lookAhead ? incomingTime : nearTime)[index];
				const auto& signal = lookAhead ? incoming : near;
				if (lastGap != nextNear && (frame.gap != 0 || frame.restart))
				{
					if (frame.restart && filledBlock != 0)
						break;
					lastGap = nextNear;
					gapFrames = frame.gap;
					restart |= frame.restart;
				}

				if (gapFrames < 0)
				{
					// Overlapping microphone buffers repeat time the canceller already heard.
					for (unsigned channel = 0; channel < channels; ++channel)
						cancelled[channel][nextNear % (2 * maxBlock)] = signal[channel][index];
					++gapFrames;
					++nextNear;
					continue;
				}

				const double time = frame.time - gapFrames * period;
				far[filledBlock] = pcm(history.sample(time + leadAt(time), period));
				if (gapFrames != 0)
				{
					destination[filledBlock] = std::numeric_limits<uint64_t>::max();
					--gapFrames;
				}
				else
				{
					destination[filledBlock] = nextNear++;
					for (unsigned channel = 0; channel < channels; ++channel)
						input[channel][filledBlock] = signal[channel][index];
				}
				++filledBlock;
			}
			if (filledBlock == 0)
			{
				realign |= restart;
				continue;
			}
			std::fill(far.begin() + filledBlock, far.begin() + block, 0);
			cancelBlock(input, destination, filledBlock, history.takeRestart() || restart);
		}
	}

	void cancelBlock(const std::array<std::array<spx_int16_t, maxBlock>, maxChannels>& input,
		const std::array<uint64_t, maxBlock>& destination, unsigned filledBlock, bool restart)
	{
		const bool hasReference = std::any_of(far.begin(), far.begin() + block, [](auto v) { return v != 0; });
		if (restart)
		{
			for (unsigned channel = 0; channel < channels; ++channel)
				speex_echo_state_reset(microphones[channel].echo.get());
			if (hasReference || tail != 0)
				protectThroughWet = writtenWet + micRate * tailBlocks / blocksPerSecond;
			tail = 0;
		}

		const bool wasActive = tail != 0;
		tail = hasReference ? tailBlocks : (wasActive ? tail - 1 : 0);
		const bool active = hasReference || wasActive;
		for (unsigned channel = 0; channel < channels; ++channel)
		{
			auto& filters = microphones[channel];
			std::array<spx_int16_t, maxBlock> residual;
			if (active)
				speex_echo_cancellation(filters.echo.get(), input[channel].data(), far.data(), residual.data());
			else
				std::copy_n(input[channel].data(), block, residual.data());

			for (unsigned i = 0; i < filledBlock; ++i)
				if (destination[i] != std::numeric_limits<uint64_t>::max())
					cancelled[channel][destination[i] % (2 * maxBlock)] = residual[i];

			filters.connectEcho(active);
			if (wasActive && tail == 0)
				speex_echo_state_reset(filters.echo.get());
		}
	}

	// The second captured block leaves time for the matching playback callback to arrive.
	void processBlock()
	{
		align();
		const uint64_t base = processedFrames - 2 * block;
		cancelUntil(base);
		for (unsigned channel = 0; channel < channels; ++channel)
		{
			auto& filters = microphones[channel];
			std::array<spx_int16_t, maxBlock> plain;
			std::array<spx_int16_t, maxBlock> automatic;
			for (unsigned i = 0; i < block; ++i)
				plain[i] = cancelled[channel][(base + i) % (2 * maxBlock)];
			std::copy_n(plain.data(), block, automatic.data());
			// Keep both overlap windows warm so gain can change inside a block.
			speex_preprocess_run(filters.plain.get(), plain.data());
			speex_preprocess_run(filters.automatic.get(), automatic.data());
			for (unsigned i = 0; i < block; ++i)
			{
				processed[(i * 2) * channels + channel] = plain[i] / pcmScale;
				processed[(i * 2 + 1) * channels + channel] = automatic[i] / pcmScale;
			}
		}

		const unsigned produced = convert(toMic, 2 * channels, processed.data(), block,
			output.data(), maxDeviceBlock);
		for (unsigned i = 0; i < produced; ++i, ++writtenWet)
			std::copy_n(output.data() + i * 2 * channels, 2 * channels,
				wet.data() + (writtenWet % wetCapacity) * 2 * channels);
	}

	void capture(float* samples, size_t frames, double stamp, double sampleTime)
	{
		if (frames == 0)
			return;

		// Relaxed is enough for the controls because they publish no other state.
		if (micFrames == 0)
		{
			dryMix = bypass.load(std::memory_order_relaxed);
			gainMix = gain.load(std::memory_order_relaxed);
		}
		const double position = micFrames / microphone.sampleRate;
		const auto update = micClock.observe(stamp, position, sampleTime, microphone.sampleRate);
		const double step = double(micRate) / (processingRate * microphone.sampleRate);
		if (update.restart)
		{
			pendingRestart = true;
			pendingGap = 0;
		}
		else
			pendingGap += static_cast<int>(std::round(update.gap / step));

		if (update.recheck)
			recheckBlocks = 2 * blocksPerSecond;
		const double delay = inputDelay(fromMic) / microphone.sampleRate;
		std::array<float, chunkFrames * maxChannels> clean;
		std::array<float, maxConverted * maxChannels> converted;
		for (size_t offset = 0; offset < frames;)
		{
			reference.drain([this](ReferenceSample sample) { history.append(sample); });
			const unsigned count = std::min<size_t>(chunkFrames, frames - offset);
			float* chunk = samples + offset * channels;
			for (unsigned i = 0; i < count * channels; ++i)
				clean[i] = boundedSample(chunk[i]);
			const unsigned produced = convert(fromMic, channels, clean.data(), count, converted.data(),
				maxConverted);
			for (unsigned i = 0; i < produced; ++i, ++processedFrames)
			{
				if (filled == block)
				{
					if (processedFrames > block)
						processBlock();
					near.swap(incoming);
					nearTime.swap(incomingTime);
					filled = 0;
				}
				for (unsigned channel = 0; channel < channels; ++channel)
					incoming[channel][filled] = pcm(converted[i * channels + channel]);
				incomingTime[filled] = {micClock.at(processedFrames * step - delay), pendingGap, pendingRestart};
				pendingGap = 0;
				pendingRestart = false;
				++filled;
			}

			const bool dryEnabled = bypass.load(std::memory_order_relaxed);
			const bool gainEnabled = gain.load(std::memory_order_relaxed);
			for (unsigned i = 0; i < count; ++i, ++micFrames)
			{
				const float dryWeight = fadeWeight(dryMix);
				const float gainWeight = fadeWeight(gainMix);
				float* delayed = dry.data() + (micFrames % latency) * channels;
				const uint64_t wetFrame = micFrames - wetStart;
				const float* ready = micFrames >= wetStart && wetFrame < writtenWet
					? wet.data() + (wetFrame % wetCapacity) * 2 * channels : nullptr;
				for (unsigned channel = 0; channel < channels; ++channel)
				{
					float& sample = chunk[i * channels + channel];
					const float drySample = delayed[channel];
					delayed[channel] = finiteSample(sample);
					float wetSample = ready ? boundedSample(mix(ready[channel],
						ready[channels + channel], gainWeight)) : 0.0f;
					if (ready && wetFrame < protectThroughWet)
					{
						const float peak = std::abs(drySample);
						wetSample = std::clamp(wetSample, -peak, peak);
					}
					sample = mix(wetSample, drySample, dryWeight);
				}
				dryMix = advanceMix(dryMix, dryEnabled, fadeStep);
				gainMix = advanceMix(gainMix, gainEnabled, fadeStep);
			}
			offset += count;
		}
	}
};

VoiceProcessor::VoiceProcessor(const Format& microphone, const Format& speaker)
	: m_state(std::make_unique<State>(microphone, speaker))
{
}

VoiceProcessor::~VoiceProcessor() = default;

void VoiceProcessor::playback(const float* samples, size_t frames, double hostSeconds, double sampleTime)
{
	if (frames != 0)
		m_state->playback(samples, frames, hostSeconds, sampleTime);
}

void VoiceProcessor::capture(float* samples, size_t frames, double hostSeconds, double sampleTime)
{
	m_state->capture(samples, frames, hostSeconds, sampleTime);
}

size_t VoiceProcessor::latencyFrames() const
{
	return m_state->latency;
}

void VoiceProcessor::setBypass(bool bypass)
{
	// Relaxed is enough because the setting publishes no other state.
	m_state->bypass.store(bypass, std::memory_order_relaxed);
}

void VoiceProcessor::setAutomaticGain(bool enabled)
{
	// Relaxed is enough because the setting publishes no other state.
	m_state->gain.store(enabled, std::memory_order_relaxed);
}

void VoiceProcessor::reset()
{
	// GUESS: Reset the stream and filters but keep the caller's controls.
	auto state = std::make_unique<State>(m_state->microphone, m_state->speaker);
	// The endpoints are stopped, so the control copies need no ordering.
	state->bypass.store(m_state->bypass.load(std::memory_order_relaxed), std::memory_order_relaxed);
	state->gain.store(m_state->gain.load(std::memory_order_relaxed), std::memory_order_relaxed);
	m_state.swap(state);
}
