// Audio blocks in memory that only allows whole 32 bit accesses
#include "word_memory.h"

#include <cstring>
#include <vector>

#include "check.h"

using namespace esphome::matrixio;

int main() {
  WordMemory memory;
  CHECK(!memory.ready(), "ready without memory");
  CHECK(memory.allocate(3 * 1024), "allocation failed");
  CHECK(memory.ready(), "not ready after the allocation");

  std::vector<uint8_t> block[3];
  for (int b = 0; b < 3; b++) {
    block[b].resize(1024);
    for (int i = 0; i < 1024; i++) block[b][i] = static_cast<uint8_t>(i * 7 + b * 31);
    memory.write(b * 1024, block[b].data(), 1024);
  }
  for (int b = 0; b < 3; b++) {
    // the other side may be unaligned
    std::vector<uint8_t> out(1025, 0xEE);
    memory.read(b * 1024, out.data() + 1, 1024);
    CHECK(std::memcmp(out.data() + 1, block[b].data(), 1024) == 0, "block %d differs", b);
    CHECK(out[0] == 0xEE, "wrote before the target");
  }

  // The last chunk of a playback can have any even length
  uint8_t out[8];
  std::memset(out, 0xEE, sizeof(out));
  memory.write(1024, "abcdef", 6);
  memory.read(1024, out, 6);
  CHECK(std::memcmp(out, "abcdef", 6) == 0, "short block differs");
  CHECK(out[6] == 0xEE && out[7] == 0xEE, "wrote behind the target");
  uint8_t next[4];
  memory.read(2048, next, 4);
  CHECK(std::memcmp(next, block[2].data(), 4) == 0, "neighbour overwritten");
  return report("word_memory");
}
