/** @file line_worker_codec.hpp
 * @brief Private line vision wire format. Identity, time and scale checks belong to Reference.
 */
#pragma once

#include <cstddef>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "onboard_control/line_reference.hpp"

namespace onboard_control::line::worker_codec
{
using Json = nlohmann::json;
using Error = Json::exception;

inline Json xy(const Vec2 & value) {return {value.x(), value.y()};}

/** Send the frozen raw geometry only, never a signed offset from a previous segment. */
inline std::string encode(const Input & in, const std::optional<Geometry> & seed)
{
  const auto & b = in.basis;
  const auto & q = in.attitude;
  Json payload{{"task", in.task}, {"segment", in.segment}, {"generation", in.generation},
    {"now_ns", in.now_ns}, {"raw_ns", in.raw_ns}, {"raw_arrival_ns", in.raw_arrival_ns},
    {"session", b.session},
    {"revision", b.revision}, {"known", b.known}, {"corrected", b.corrected},
    {"origin", {b.origin.x(), b.origin.y(), b.origin.z()}},
    {"translation", xy(b.translation)}, {"yaw", b.yaw}, {"ground_z", in.ground_z},
    {"start", xy(in.start)}, {"goal", xy(in.goal)},
    {"raw", {in.raw.x(), in.raw.y(), in.raw.z()}}, {"xyzw", {q.x(), q.y(), q.z(), q.w()}}};
  if (seed) {
    payload["seed"] = {{"point", xy(seed->point)}, {"direction", xy(seed->direction)},
      {"observed_at", xy(seed->observed_at)}, {"position_quality", seed->position_quality},
      {"direction_quality", seed->direction_quality}, {"span", seed->span},
      {"sigma_rad", seed->sigma_rad}, {"stamp_ns", seed->stamp_ns}};
    if (seed->anchor) {
      payload["seed"]["anchor"] = {{"point", xy(seed->anchor->point)},
        {"direction", xy(seed->anchor->direction)}};
    }
  }
  return payload.dump();
}

/** A valid status becomes the exit diagnostic. An observation clears it before field checks.
 * Malformed JSON or a non-string status leaves the previous diagnostic intact.
 */
inline std::optional<Observation> decode(
  const char * data, std::size_t size, std::string & status)
{
  const auto body = Json::parse(data, data + size);
  if (body.contains("status")) {
    status = body.at("status").get<std::string>();
    return {};
  }
  status.clear();
  Observation result{body.at("task"), body.at("segment"), body.at("generation"),
    body.at("revision"), body.at("session"), body.at("reason"), body.at("stamp_ns"), {}};
  const auto point = [](const Json & value) -> Vec2 {
      return {value.at(0).get<double>(), value.at(1).get<double>()};
    };
  result.unresolved = body.value("unresolved", false);
  if (result.unresolved && body.contains("unresolved_at")) {
    result.unresolved_at = point(body.at("unresolved_at"));
  }
  if (body.contains("geometry")) {
    const auto & g = body.at("geometry");
    result.geometry = Geometry{point(g.at("point")), point(g.at("direction")),
      point(g.at("observed_at")), g.at("position_quality"), g.at("direction_quality"),
      g.at("span"), g.at("sigma_rad"), g.at("stamp_ns")};
    result.geometry->tape_width_m = g.value("tape_width_m", result.geometry->tape_width_m);
    if (g.contains("anchor")) {
      const auto & anchor = g.at("anchor");
      result.geometry->anchor = Anchor{point(anchor.at("point")), point(anchor.at("direction"))};
    }
  }
  return result;
}
}  // namespace onboard_control::line::worker_codec
