#include "adp/common/crc32.hpp"
#include "adp/common/frame_envelope.hpp"
#include "adp/common/sensor_clock.hpp"
#include "adp/recorder/async_recorder.hpp"
#include "adp/recorder/bounded_ring_buffer.hpp"
#include "adp/recorder/payload_buffer_pool.hpp"
#include "adp/replay/indexed_replay_reader.hpp"
#include "adp/replay/replay_scheduler.hpp"
#include "adp/simulator/fault_injector.hpp"
#include "adp/simulator/payload_generator.hpp"
#include "adp/storage/chunk_writer.hpp"
#include "adp/storage/disk_chunk_store.hpp"
#include "adp/storage/frame_codec.hpp"
#include "adp/synchronizer/approximate_synchronizer.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

int failures = 0;

void check(bool condition, std::string_view message) {
  if (!condition) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

adp::common::FrameEnvelope make_frame(adp::common::SensorType sensor,
                                      std::uint64_t sequence,
                                      std::int64_t time_ns) {
  adp::common::FrameEnvelope frame;
  frame.sensor = sensor;
  frame.sequence = sequence;
  frame.sensor_time_ns = time_ns;
  frame.publish_monotonic_ns = time_ns + 1'000;
  frame.log_time_ns = time_ns + 2'000;
  frame.write_time_ns = time_ns + 3'000;
  frame.payload = {static_cast<std::uint8_t>(sequence & 0xFFU), 2U, 3U, 4U};
  switch (sensor) {
    case adp::common::SensorType::Camera:
      frame.schema_id = "test.camera.v1";
      frame.topic = "/test/camera";
      frame.descriptor = adp::common::CameraDescriptor{
          .width = 1, .height = 1, .step = 3, .encoding = "rgb8"};
      break;
    case adp::common::SensorType::Lidar:
      frame.schema_id = "test.lidar.v1";
      frame.topic = "/test/lidar";
      frame.descriptor = adp::common::LidarDescriptor{
          .point_count = 1, .point_stride_bytes = 16, .fields = "x,y,z,i"};
      break;
    case adp::common::SensorType::Imu:
      frame.schema_id = "test.imu.v1";
      frame.topic = "/test/imu";
      frame.descriptor = adp::common::ImuDescriptor{
          .field_count = 1, .scalar_type = "float64-le"};
      break;
  }
  frame.seal();
  return frame;
}

void test_crc32() {
  std::vector<std::uint8_t> payload{1U, 2U, 3U, 4U};
  const auto before = adp::common::crc32(payload);
  payload[2] ^= 0xFFU;
  check(adp::common::crc32(payload) != before,
        "CRC32 must detect a one-byte mutation");
}

void test_sensor_clock() {
  adp::common::SensorClock clock(adp::common::SensorType::Lidar, -2.0, 0.0,
                                 0.0, "fixed");
  clock.set_fault(60.0, 20'000.0);
  const auto sample = clock.sample(10'000'000'000LL);
  check(sample.sensor_time_ns == 10'258'000'000LL,
        "clock must combine offset and accumulated drift");
  check(sample.drift_ppm == 20'000.0,
        "clock must expose the active drift value");
}

void test_payload_generators() {
  adp::simulator::CameraPayloadGenerator camera;
  adp::simulator::LidarPayloadGenerator lidar;
  adp::simulator::ImuPayloadGenerator imu;

  auto camera_payload = camera.generate(7U);
  auto lidar_payload = lidar.generate(2U);
  auto imu_payload = imu.generate(2'500'000'000LL);

  check(camera_payload.bytes.size() == adp::simulator::kCameraPayloadBytes,
        "camera payload must contain 640x360 RGB8 bytes");
  check(lidar_payload.bytes.size() == adp::simulator::kLidarPayloadBytes,
        "lidar payload must contain 12K XYZI points");
  check(imu_payload.bytes.size() == adp::simulator::kImuPayloadBytes,
        "imu payload must contain 37 float64 fields");

  adp::common::ClockSample clock{.sensor_time_ns = 123'000'000LL};
  auto envelope = adp::simulator::make_envelope(
      adp::common::SensorType::Camera, 7U, clock, 120'000'000LL,
      std::move(camera_payload));
  check(envelope.payload_integrity_ok(),
        "sealed envelope must pass payload CRC validation");
  envelope.payload[0] ^= 0xFFU;
  check(!envelope.payload_integrity_ok(),
        "envelope must fail CRC after byte corruption");
}

void test_bounded_ring_buffer() {
  struct Item {
    int id;
    std::vector<std::uint8_t> payload;
  };
  using Ring = adp::recorder::BoundedByteRingBuffer<Item>;
  Ring ring(3U, 8U,
            [](const Item& item) { return item.payload.size(); },
            adp::recorder::OverflowPolicy::DropOldest);

  static_cast<void>(ring.try_push(Item{1, std::vector<std::uint8_t>(4U)}));
  static_cast<void>(ring.try_push(Item{2, std::vector<std::uint8_t>(4U)}));
  auto result = ring.try_push(Item{3, std::vector<std::uint8_t>(4U)});

  check(result.accepted, "drop-oldest policy must accept the newest item");
  check(result.dropped.size() == 1U && result.dropped.front().id == 1,
        "ring must drop the oldest item when byte capacity is exceeded");
  check(ring.snapshot().bytes == 8U,
        "ring must account the real payload byte size");
  const auto first = ring.try_pop();
  const auto second = ring.try_pop();
  check(first.has_value() && first->id == 2,
        "ring must preserve FIFO ordering after wraparound");
  check(second.has_value() && second->id == 3,
        "ring must retain the accepted newest item");
}

void test_frame_codec() {
  const auto source = make_frame(adp::common::SensorType::Lidar, 42U, 100'000U);
  const auto bytes = adp::storage::FrameCodec::encode(source);
  adp::common::FrameEnvelope decoded;
  std::string error;
  check(adp::storage::FrameCodec::decode(bytes, decoded, &error),
        "frame codec must decode an encoded envelope");
  check(decoded.sensor == source.sensor && decoded.sequence == source.sequence,
        "frame codec must preserve sensor identity and sequence");
  check(decoded.sensor_time_ns == source.sensor_time_ns &&
            decoded.log_time_ns == source.log_time_ns,
        "frame codec must preserve sensor and log timestamps");
  check(decoded.payload == source.payload && decoded.payload_integrity_ok(),
        "frame codec must preserve payload bytes and CRC");
}

void test_chunk_writer_and_replay() {
  adp::storage::InMemoryChunkStore store(64U * 1024U);
  adp::storage::ChunkWriter writer(store, 260U);
  const std::vector<std::pair<adp::common::SensorType, std::int64_t>> input{
      {adp::common::SensorType::Camera, 300'000U},
      {adp::common::SensorType::Lidar, 100'000U},
      {adp::common::SensorType::Imu, 200'000U},
      {adp::common::SensorType::Camera, 600'000U},
      {adp::common::SensorType::Lidar, 400'000U},
      {adp::common::SensorType::Imu, 500'000U},
  };
  for (std::size_t index = 0; index < input.size(); ++index) {
    check(writer.write(make_frame(input[index].first, index, input[index].second)),
          "chunk writer must accept a valid frame");
  }
  check(writer.flush(), "chunk writer must commit its final partial chunk");
  const auto store_snapshot = store.snapshot();
  check(store_snapshot.chunks > 1U && store_snapshot.messages == input.size(),
        "chunk writer must split records and preserve message count");

  adp::replay::IndexedReplayReader replay(store);
  std::int64_t previous_log_time = -1;
  std::size_t replayed = 0;
  while (true) {
    auto result = replay.next();
    if (result.status == adp::replay::ReadStatus::End) {
      break;
    }
    check(static_cast<bool>(result),
          "indexed replay must decode every unmodified record");
    if (!result) {
      continue;
    }
    check(result.envelope.log_time_ns >= previous_log_time,
          "K-way replay must return globally ordered log timestamps");
    previous_log_time = result.envelope.log_time_ns;
    ++replayed;
  }
  check(replayed == input.size(), "indexed replay must return every message");

  replay.seek(350'000U);
  const auto seeked = replay.next();
  check(seeked && seeked.envelope.log_time_ns >= 350'000U,
        "replay seek must use message indexes to reach the requested time");

  auto chunks = store.chunks();
  auto damaged = std::make_shared<adp::storage::Chunk>(*chunks.front());
  const auto& first_index = damaged->messages.front();
  damaged->data[static_cast<std::size_t>(first_index.offset)] ^= 0xFFU;
  adp::replay::IndexedReplayReader corrupted_reader(
      std::vector<std::shared_ptr<const adp::storage::Chunk>>{damaged});
  bool detected = false;
  while (true) {
    const auto result = corrupted_reader.next();
    if (result.status == adp::replay::ReadStatus::End) {
      break;
    }
    detected = detected ||
               result.status == adp::replay::ReadStatus::RecordCrcMismatch;
  }
  check(detected, "replay must detect corruption in serialized chunk bytes");
}

void test_approximate_synchronizer() {
  adp::synchronizer::ApproximateSynchronizer synchronizer(
      15'000'000LL, 80'000'000LL, 500'000'000LL);
  auto lidar = make_frame(adp::common::SensorType::Lidar, 1U, 108'000'000LL);
  auto camera = make_frame(adp::common::SensorType::Camera, 1U, 100'000'000LL);
  auto imu = make_frame(adp::common::SensorType::Imu, 1U, 98'000'000LL);
  static_cast<void>(synchronizer.ingest(std::move(lidar)));
  static_cast<void>(synchronizer.ingest(std::move(camera)));
  const auto ready = synchronizer.ingest(std::move(imu));
  check(ready.size() == 1U, "synchronizer must match an out-of-order triplet");
  check(ready.front().lidar_delta_ns == 8'000'000LL &&
            ready.front().imu_delta_ns == -2'000'000LL,
        "synchronizer must report signed timestamp deltas");

  static_cast<void>(synchronizer.ingest(
      make_frame(adp::common::SensorType::Camera, 2U, 200'000'000LL)));
  static_cast<void>(synchronizer.ingest(
      make_frame(adp::common::SensorType::Imu, 3U, 400'000'000LL)));
  check(synchronizer.snapshot().camera_timeouts == 1U,
        "synchronizer must time out an unmatched camera anchor");
}

void test_payload_buffer_pool() {
  adp::recorder::PayloadBufferPool pool(3U, 1'024U);
  check(pool.preallocate(2U, 256U),
        "buffer pool must preallocate within configured limits");
  auto first = pool.acquire(128U);
  auto second = pool.acquire(200U);
  auto third = pool.acquire(400U);
  check(first.has_value() && second.has_value() && third.has_value(),
        "buffer pool must reuse and grow buffers within its budget");
  check(!pool.acquire(16U).has_value(),
        "buffer pool must report exhaustion instead of growing unbounded");
  pool.recycle(std::move(*first));
  pool.recycle(std::move(*second));
  pool.recycle(std::move(*third));
  const auto snapshot = pool.snapshot();
  check(snapshot.in_use_buffers == 0U && snapshot.available_buffers == 3U,
        "all acquired buffers must return to the pool");
}

void test_async_recorder() {
  std::vector<std::uint64_t> written;
  const std::array<adp::recorder::AsyncRecorder::QueueConfig, 3> configs{{
      {.max_items = 8U, .max_bytes = 1'024U},
      {.max_items = 8U, .max_bytes = 1'024U},
      {.max_items = 8U, .max_bytes = 1'024U},
  }};
  adp::recorder::AsyncRecorder recorder(
      configs,
      [&](const adp::common::FrameEnvelope& envelope) {
        written.push_back(envelope.sequence);
        return true;
      });
  recorder.start();
  check(recorder.submit(
            make_frame(adp::common::SensorType::Camera, 1U, 1'000U)),
        "async recorder must accept camera data while running");
  check(recorder.submit(
            make_frame(adp::common::SensorType::Lidar, 2U, 2'000U)),
        "async recorder must accept lidar data while running");
  check(recorder.submit(
            make_frame(adp::common::SensorType::Imu, 3U, 3'000U)),
        "async recorder must accept imu data while running");
  recorder.stop();
  const auto snapshot = recorder.snapshot();
  check(written.size() == 3U && snapshot.written_bytes == 12U,
        "async recorder must drain all topics before stopping");
  check(snapshot.pending_items == 0U && !snapshot.running,
        "async recorder must stop with no pending messages");
}

void test_disk_chunk_recovery() {
  const auto unique = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto directory = std::filesystem::current_path() /
                         ("adp_core_test_recording_" + std::to_string(unique));
  {
    adp::storage::DiskChunkStore disk(directory);
    adp::storage::ChunkWriter writer(disk, 260U, disk.next_chunk_id());
    check(writer.write(
              make_frame(adp::common::SensorType::Camera, 1U, 10'000U)) &&
              writer.write(
                  make_frame(adp::common::SensorType::Lidar, 2U, 20'000U)) &&
              writer.flush(),
          "disk chunk store must atomically commit valid chunks");
  }
  {
    adp::storage::DiskChunkStore recovered(directory);
    const auto snapshot = recovered.snapshot();
    check(snapshot.chunks > 0U && snapshot.messages == 2U,
          "disk chunk store must recover committed chunks after restart");
    adp::replay::IndexedReplayReader reader(recovered.chunks());
    check(reader.message_count() == 2U,
          "recovered disk chunks must remain replayable");
  }
  std::error_code error;
  std::filesystem::remove_all(directory, error);
  check(!error, "disk chunk test must clean up its private test directory");
}

void test_replay_scheduler_and_faults() {
  adp::storage::InMemoryChunkStore store(64U * 1024U);
  adp::storage::ChunkWriter writer(store, 1'024U);
  static_cast<void>(writer.write(
      make_frame(adp::common::SensorType::Camera, 1U, 0U)));
  static_cast<void>(writer.write(
      make_frame(adp::common::SensorType::Lidar, 2U, 1'000'000U)));
  static_cast<void>(writer.write(
      make_frame(adp::common::SensorType::Imu, 3U, 2'000'000U)));
  static_cast<void>(writer.flush());
  adp::replay::IndexedReplayReader reader(store);
  std::vector<std::uint64_t> published;
  adp::replay::ReplayScheduler scheduler(
      reader, [&](adp::common::FrameEnvelope envelope) {
        published.push_back(envelope.sequence);
        return true;
      });
  scheduler.set_speed(1'000.0);
  scheduler.run(0);
  check(published.size() == 3U && scheduler.snapshot().read_failures == 0U,
        "replay scheduler must publish every valid indexed message");

  std::array<adp::simulator::SensorFaultConfig, 3> configs{};
  configs[0].corrupt_every_n = 1U;
  configs[1].drop_every_n = 1U;
  adp::simulator::FaultInjector faults(configs, "test");
  auto camera = make_frame(adp::common::SensorType::Camera, 1U, 0U);
  const auto corruption = faults.apply(camera, 0U);
  auto lidar = make_frame(adp::common::SensorType::Lidar, 1U, 0U);
  const auto drop = faults.apply(lidar, 0U);
  check(corruption.corrupted && !camera.payload_integrity_ok() &&
            adp::common::has_fault(
                camera.fault_flags,
                adp::common::FaultFlag::PayloadCorrupted),
        "fault injector must create observable payload corruption");
  check(drop.dropped, "fault injector must apply deterministic packet loss");
}

}  // namespace

int main() {
  test_crc32();
  test_sensor_clock();
  test_payload_generators();
  test_bounded_ring_buffer();
  test_frame_codec();
  test_chunk_writer_and_replay();
  test_approximate_synchronizer();
  test_payload_buffer_pool();
  test_async_recorder();
  test_disk_chunk_recovery();
  test_replay_scheduler_and_faults();
  if (failures == 0) {
    std::cout << "All ADP C++ core tests passed\n";
    return 0;
  }
  std::cerr << failures << " test assertion(s) failed\n";
  return 1;
}
