#include "adp/common/frame_envelope.hpp"
#include "adp/common/sensor_clock.hpp"
#include "adp/recorder/async_recorder.hpp"
#include "adp/recorder/payload_buffer_pool.hpp"
#include "adp/replay/indexed_replay_reader.hpp"
#include "adp/replay/replay_scheduler.hpp"
#include "adp/simulator/fault_injector.hpp"
#include "adp/simulator/payload_generator.hpp"
#include "adp/storage/chunk_writer.hpp"
#include "adp/storage/disk_chunk_store.hpp"
#include "adp/synchronizer/approximate_synchronizer.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using Envelope = adp::common::FrameEnvelope;

constexpr std::size_t sensor_index(adp::common::SensorType sensor) noexcept {
  return static_cast<std::size_t>(sensor);
}

struct Schedule {
  adp::common::SensorType sensor;
  std::int64_t interval_ns;
  std::int64_t next_due_ns{0};
  std::uint64_t sequence{0};
};

std::int64_t integer_option(int argc, char** argv, std::string_view name,
                            std::int64_t fallback) {
  for (int index = 1; index + 1 < argc; ++index) {
    if (std::string_view{argv[index]} == name) {
      const auto value = std::strtoll(argv[index + 1], nullptr, 10);
      return value > 0 ? value : fallback;
    }
  }
  return fallback;
}

double double_option(int argc, char** argv, std::string_view name,
                     double fallback) {
  for (int index = 1; index + 1 < argc; ++index) {
    if (std::string_view{argv[index]} == name) {
      const auto value = std::strtod(argv[index + 1], nullptr);
      return value > 0.0 ? value : fallback;
    }
  }
  return fallback;
}

std::filesystem::path path_option(int argc, char** argv, std::string_view name,
                                  std::filesystem::path fallback) {
  for (int index = 1; index + 1 < argc; ++index) {
    if (std::string_view{argv[index]} == name) {
      return argv[index + 1];
    }
  }
  return fallback;
}

bool has_flag(int argc, char** argv, std::string_view flag) {
  for (int index = 1; index < argc; ++index) {
    if (std::string_view{argv[index]} == flag) {
      return true;
    }
  }
  return false;
}

std::size_t payload_bytes(adp::common::SensorType sensor) noexcept {
  switch (sensor) {
    case adp::common::SensorType::Camera:
      return adp::simulator::kCameraPayloadBytes;
    case adp::common::SensorType::Lidar:
      return adp::simulator::kLidarPayloadBytes;
    case adp::common::SensorType::Imu:
      return adp::simulator::kImuPayloadBytes;
  }
  return 0U;
}

std::string format_megabytes(std::uint64_t bytes) {
  const auto megabytes = static_cast<double>(bytes) / 1'000'000.0;
  std::string output(32U, '\0');
  const auto length = std::snprintf(output.data(), output.size(), "%.2f MB",
                                    megabytes);
  output.resize(length > 0 ? static_cast<std::size_t>(length) : 0U);
  return output;
}

}  // namespace

int main(int argc, char** argv) {
  const auto duration_ms = integer_option(argc, argv, "--duration-ms", 1'000);
  const auto writer_delay_ms =
      integer_option(argc, argv, "--writer-delay-ms", 0);
  const auto replay_speed =
      double_option(argc, argv, "--replay-speed", 1.0);
  const auto output_directory = path_option(
      argc, argv, "--output-dir", std::filesystem::path{"adp_recording"});
  const auto inject_clock_fault = has_flag(argc, argv, "--lidar-clock-fault");
  const auto inject_corruption = has_flag(argc, argv, "--payload-corruption");
  const auto inject_drop = has_flag(argc, argv, "--dds-drop");
  const auto inject_imu_stop = has_flag(argc, argv, "--imu-stop");

  adp::recorder::PayloadBufferPool payload_pool(512U, 64U * 1024U * 1024U);
  const auto pool_ready =
      payload_pool.preallocate(40U, adp::simulator::kCameraPayloadBytes) &&
      payload_pool.preallocate(32U, adp::simulator::kLidarPayloadBytes) &&
      payload_pool.preallocate(256U, adp::simulator::kImuPayloadBytes);
  if (!pool_ready) {
    std::cerr << "failed to preallocate payload buffer pool\n";
    return EXIT_FAILURE;
  }

  adp::storage::InMemoryChunkStore memory_store(256U * 1024U * 1024U);
  adp::storage::DiskChunkStore disk_store(output_directory);
  adp::storage::CompositeChunkSink chunk_sinks({&memory_store, &disk_store});
  adp::storage::ChunkWriter chunk_writer(
      chunk_sinks, 8U * 1024U * 1024U, disk_store.next_chunk_id());

  std::atomic<std::uint64_t> writer_crc_failures{0};
  const std::array<adp::recorder::AsyncRecorder::QueueConfig, 3> queue_configs{{
      {.max_items = 64U, .max_bytes = 24U * 1024U * 1024U},
      {.max_items = 64U, .max_bytes = 8U * 1024U * 1024U},
      {.max_items = 512U, .max_bytes = 64U * 1024U},
  }};
  adp::recorder::AsyncRecorder recorder(
      queue_configs,
      [&](const Envelope& envelope) {
        if (writer_delay_ms > 0) {
          std::this_thread::sleep_for(
              std::chrono::milliseconds{writer_delay_ms});
        }
        if (!envelope.payload_integrity_ok()) {
          writer_crc_failures.fetch_add(1U, std::memory_order_relaxed);
        }
        return chunk_writer.write(envelope);
      },
      [&] { return chunk_writer.flush(); },
      [&](std::vector<std::uint8_t> buffer) {
        payload_pool.recycle(std::move(buffer));
      });
  recorder.start();

  adp::common::SensorClock camera_clock(
      adp::common::SensorType::Camera, 3.0, 0.0, 0.7, "adp");
  adp::common::SensorClock lidar_clock(
      adp::common::SensorType::Lidar, -2.0, 0.0, 0.7, "adp");
  adp::common::SensorClock imu_clock(
      adp::common::SensorType::Imu, 0.0, 0.0, 0.35, "adp");
  if (inject_clock_fault) {
    lidar_clock.set_fault(60.0, 20'000.0);
  }
  const auto clock_for = [&](adp::common::SensorType sensor)
      -> adp::common::SensorClock& {
    switch (sensor) {
      case adp::common::SensorType::Camera:
        return camera_clock;
      case adp::common::SensorType::Lidar:
        return lidar_clock;
      case adp::common::SensorType::Imu:
        return imu_clock;
    }
    return camera_clock;
  };

  adp::simulator::CameraPayloadGenerator camera_generator;
  adp::simulator::LidarPayloadGenerator lidar_generator;
  adp::simulator::ImuPayloadGenerator imu_generator;
  const auto generate_payload =
      [&](adp::common::SensorType sensor, std::uint64_t sequence,
          std::int64_t sensor_time_ns, std::vector<std::uint8_t> reusable) {
        switch (sensor) {
          case adp::common::SensorType::Camera:
            return camera_generator.generate(sequence, std::move(reusable));
          case adp::common::SensorType::Lidar:
            return lidar_generator.generate(sequence, std::move(reusable));
          case adp::common::SensorType::Imu:
            return imu_generator.generate(sensor_time_ns, std::move(reusable));
        }
        return camera_generator.generate(sequence, std::move(reusable));
      };

  std::array<adp::simulator::SensorFaultConfig, 3> fault_configs{};
  fault_configs[sensor_index(adp::common::SensorType::Camera)] = {
      .drop_every_n = inject_drop ? 20U : 0U,
      .corrupt_every_n = inject_corruption ? 30U : 0U,
      .fixed_delay_ns = 2'000'000LL,
      .jitter_ns = 1'000'000LL,
  };
  fault_configs[sensor_index(adp::common::SensorType::Lidar)] = {
      .drop_every_n = inject_drop ? 7U : 0U,
      .fixed_delay_ns = 4'000'000LL,
      .jitter_ns = 2'000'000LL,
  };
  fault_configs[sensor_index(adp::common::SensorType::Imu)] = {
      .drop_every_n = inject_drop ? 50U : 0U,
      .fixed_delay_ns = 1'000'000LL,
      .jitter_ns = 500'000LL,
      .stop_from_ns = inject_imu_stop ? 400'000'000LL : -1LL,
      .stop_until_ns = inject_imu_stop ? 700'000'000LL : -1LL,
  };
  adp::simulator::FaultInjector fault_injector(fault_configs);

  std::array<Schedule, 3> schedules{{
      {adp::common::SensorType::Camera, 1'000'000'000LL / 30LL},
      {adp::common::SensorType::Lidar, 1'000'000'000LL / 10LL},
      {adp::common::SensorType::Imu, 1'000'000'000LL / 100LL},
  }};
  std::array<std::uint64_t, 3> generated{};
  std::uint64_t generated_bytes = 0;
  std::uint64_t pool_dropped = 0;
  const auto started_at = Clock::now();
  const auto duration_ns = duration_ms * 1'000'000LL;

  while (true) {
    auto* next = &schedules.front();
    for (auto& schedule : schedules) {
      if (schedule.next_due_ns < next->next_due_ns) {
        next = &schedule;
      }
    }
    if (next->next_due_ns > duration_ns) {
      break;
    }
    std::this_thread::sleep_until(started_at +
                                  std::chrono::nanoseconds{next->next_due_ns});
    auto reusable = payload_pool.acquire(payload_bytes(next->sensor));
    if (!reusable.has_value()) {
      ++pool_dropped;
      ++next->sequence;
      next->next_due_ns += next->interval_ns;
      continue;
    }

    const auto clock = clock_for(next->sensor).sample(next->next_due_ns);
    auto generated_payload = generate_payload(
        next->sensor, next->sequence, clock.sensor_time_ns,
        std::move(*reusable));
    const auto fault_flags = inject_clock_fault &&
                                     next->sensor == adp::common::SensorType::Lidar
                                 ? adp::common::FaultFlag::ClockDrift
                                 : adp::common::FaultFlag::None;
    auto envelope = adp::simulator::make_envelope(
        next->sensor, next->sequence, clock, next->next_due_ns,
        std::move(generated_payload), fault_flags);
    envelope.log_time_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() -
                                                             started_at)
            .count();
    ++generated[sensor_index(next->sensor)];
    generated_bytes += envelope.payload_bytes();
    const auto fault = fault_injector.apply(envelope, next->next_due_ns);
    if (fault.dropped) {
      payload_pool.recycle(std::move(envelope.payload));
    } else {
      static_cast<void>(recorder.submit(std::move(envelope)));
    }
    ++next->sequence;
    next->next_due_ns += next->interval_ns;
  }
  recorder.stop();

  adp::replay::IndexedReplayReader replay_reader(memory_store);
  adp::synchronizer::ApproximateSynchronizer synchronizer(
      50'000'000LL, 200'000'000LL, 2'000'000'000LL);
  std::uint64_t synchronized_sets = 0;
  std::int64_t replay_clock_ns = 0;
  adp::replay::ReplayScheduler scheduler(
      replay_reader,
      [&](Envelope envelope) {
        auto ready = synchronizer.ingest(std::move(envelope));
        synchronized_sets += ready.size();
        return true;
      },
      [&](std::int64_t log_time_ns) { replay_clock_ns = log_time_ns; });
  scheduler.set_speed(replay_speed);
  scheduler.run(0);

  const auto recorder_snapshot = recorder.snapshot();
  const auto pool_snapshot = payload_pool.snapshot();
  const auto memory_snapshot = memory_store.snapshot();
  const auto disk_snapshot = disk_store.snapshot();
  const auto chunk_snapshot = chunk_writer.snapshot();
  const auto scheduler_snapshot = scheduler.snapshot();
  const auto sync_snapshot = synchronizer.snapshot();
  const auto fault_snapshot = fault_injector.snapshot();

  std::cout << "ADP C++ local pipeline\n";
  std::cout << "duration: " << duration_ms << " ms\n";
  for (const auto sensor : {adp::common::SensorType::Camera,
                            adp::common::SensorType::Lidar,
                            adp::common::SensorType::Imu}) {
    const auto index = sensor_index(sensor);
    std::cout << std::left << std::setw(8) << adp::common::sensor_name(sensor)
              << " generated=" << generated[index]
              << " written=" << recorder_snapshot.written[index]
              << " queue_dropped=" << recorder_snapshot.dropped[index]
              << " fault_dropped="
              << fault_snapshot.dropped[index] + fault_snapshot.stopped[index]
              << '\n';
  }
  std::cout << "generated payload: " << format_megabytes(generated_bytes) << '\n';
  std::cout << "written payload:   "
            << format_megabytes(recorder_snapshot.written_bytes) << '\n';
  std::cout << "pool in-use/exhausted: " << pool_snapshot.in_use_buffers << '/'
            << pool_snapshot.exhausted << " (producer drops=" << pool_dropped
            << ")\n";
  std::cout << "memory chunks/messages: " << memory_snapshot.chunks << '/'
            << memory_snapshot.messages << '\n';
  std::cout << "disk chunks/messages: " << disk_snapshot.chunks << '/'
            << disk_snapshot.messages << " at " << output_directory.string()
            << '\n';
  std::cout << "chunk rejected: " << chunk_snapshot.rejected_chunks << '\n';
  std::cout << "writer CRC failures: " << writer_crc_failures.load() << '\n';
  std::cout << "replayed/read failures: " << scheduler_snapshot.published << '/'
            << scheduler_snapshot.read_failures << '\n';
  std::cout << "replay clock/error P99: " << replay_clock_ns << " ns / "
            << scheduler_snapshot.timing_error_p99_ms << " ms\n";
  std::cout << "synchronized sets: " << synchronized_sets
            << " (camera timeouts=" << sync_snapshot.camera_timeouts << ")\n";

  const auto expected_corruption =
      fault_snapshot.corrupted[
          sensor_index(adp::common::SensorType::Camera)] > 0U;
  const auto crc_result_ok =
      expected_corruption
          ? writer_crc_failures.load() > 0U &&
                scheduler_snapshot.read_failures > 0U
          : writer_crc_failures.load() == 0U &&
                scheduler_snapshot.read_failures == 0U;
  const auto healthy = recorder_snapshot.write_failures == 0U &&
                       chunk_snapshot.rejected_chunks == 0U &&
                       scheduler_snapshot.publish_failures == 0U &&
                       pool_snapshot.in_use_buffers == 0U && crc_result_ok;
  return healthy ? EXIT_SUCCESS : EXIT_FAILURE;
}
