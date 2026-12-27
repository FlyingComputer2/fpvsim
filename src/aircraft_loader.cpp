#include <fpvsim/aircraft_loader.hpp>
#include <json/json.h>
#include <stdexcept>
#include <utility>

namespace fpvsim {
namespace {
using Value = Json::Value;

const Value& field(const Value& obj, const char* key, Json::ValueType type) {
    if (!obj.isObject() || obj[key].type() != type)
        throw std::invalid_argument(std::string("Missing or invalid ") + key);
    return obj[key];
}

double number(const Value& v, const char* key) {
    if (!v.isNumeric()) throw std::invalid_argument(std::string("Expected number in ") + key);
    return v.asDouble();
}

Body position(const Value& obj, const char* key) {
    const auto& p = field(obj, key, Json::arrayValue);
    if (p.size() != 3) throw std::invalid_argument(std::string("Expected three coordinates in ") + key);
    return {number(p[0], key), number(p[1], key), number(p[2], key)};
}
} // namespace

Aircraft load_aircraft(std::istream& input) {
    if (!input) throw std::invalid_argument("Unreadable aircraft stream");
    Json::CharReaderBuilder reader;
    Json::CharReaderBuilder::strictMode(&reader.settings_);
    Value root;
    std::string errors;
    if (!Json::parseFromStream(reader, input, &root, &errors))
        throw std::invalid_argument("Aircraft JSON: " + errors);
    if (!root.isObject() || !root["version"].isInt() || root["version"].asInt() != 1)
        throw std::invalid_argument("Expected aircraft version 1");
    const auto& i = field(root, "inertia_kg_m2", Json::objectValue);
    Aircraft aircraft{
        field(root, "name", Json::stringValue).asString(),
        {number(root["mass_kg"], "mass_kg"), number(i["xx"], "xx"), number(i["yy"], "yy"),
         number(i["zz"], "zz"), number(i["xy"], "xy"), number(i["xz"], "xz"), number(i["yz"], "yz")},
        position(root, "cg_m"), {}
    };
    for (const auto& surface : field(root, "surfaces", Json::arrayValue)) {
        LiftingSurface part{field(surface, "id", Json::stringValue).asString(), {}};
        for (const auto& s : field(surface, "stations", Json::arrayValue)) {
            part.stations.push_back({position(s, "leading_edge_m"), number(s["chord_m"], "chord_m"),
                                    number(s["incidence_rad"], "incidence_rad"),
                                    field(s, "polar_id", Json::stringValue).asString()});
        }
        aircraft.surfaces.push_back(std::move(part));
    }
    aircraft.validate();
    return aircraft;
}
} // namespace fpvsim
