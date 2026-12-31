// Sequential DataFlash framing only. Skip payloads using the declarations
// seen so far, even when they contain the sync pair or a complete fake FMT.
// Python copies the offsets before releasing the opaque storage.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace {
constexpr std::size_t types = 256;        // The on-wire type is one byte, including zero.
constexpr std::size_t header = 3;         // Sync pair and type.
constexpr std::uint8_t fmt = 128;         // Only FMT has a known layout at startup.
constexpr std::uint8_t fmt_length = 89;   // Header, type, length, name, format and labels.

struct Result {
    const void* offsets[types];
    std::size_t counts[types];
    std::size_t end;
    const char* error;
};

struct Storage {
    virtual ~Storage() = default;
};

template <typename Offset>
struct Index final : Storage {
    std::array<std::vector<Offset>, types> rows;
};

// An incomplete final frame leaves end at its first byte. Any other framing
// error is fatal. Never resume at a guessed boundary inside the file.
template <typename Offset>
Storage* scan(const std::uint8_t* data, std::size_t size, Result& out) {
    auto index = std::make_unique<Index<Offset>>();
    std::uint8_t lengths[types]{};
    const std::uint8_t* declarations[types]{};
    lengths[fmt] = fmt_length;
    std::size_t pos = 0;
    auto fail = [&](const char* message) -> Storage* {
        out.end = pos;
        out.error = message;
        return nullptr;
    };
    while (pos < size) {
        const auto* frame = data + pos;
        const auto left = size - pos;
        if (frame[0] != 0xa3 || (left > 1 && frame[1] != 0x95))
            return fail("invalid sync");
        if (left < header)
            break;
        const auto type = frame[2];
        const auto length = lengths[type];
        if (!length)
            return fail("undeclared type");
        if (length > left)
            break;
        if (type == fmt) {
            const auto id = frame[3], declared = frame[4];
            if (declared < header)
                return fail("invalid FMT length");
            if ((lengths[id] && lengths[id] != declared) ||
                (declarations[id] && std::memcmp(declarations[id], frame, fmt_length)))
                return fail("conflicting FMT");
            declarations[id] = frame;
            lengths[id] = declared;
        }
        index->rows[type].push_back(static_cast<Offset>(pos));
        pos += length;
    }
    out.end = pos;
    for (std::size_t i = 0; i < types; ++i) {
        out.offsets[i] = index->rows[i].data();
        out.counts[i] = index->rows[i].size();
    }
    return index.release();
}
}  // namespace

// Select the width once per file. Exceptions must not cross the C ABI.
extern "C" Storage* dataflash_index(const std::uint8_t* data, std::size_t size, Result* out) noexcept {
    try {
        if (size <= UINT32_MAX)
            return scan<std::uint32_t>(data, size, *out);
        return scan<std::uint64_t>(data, size, *out);
    } catch (...) {
        out->error = nullptr;
        return nullptr;
    }
}

extern "C" void dataflash_release(Storage* storage) noexcept {
    delete storage;
}
