#include <fpvsim/aircraft_loader.hpp>
#include <cassert>
#include <fstream>
#include <sstream>
#include <stdexcept>

using namespace fpvsim;

int main() {
    const Aircraft direct{"Test wing", {1.2, 0.08, 0.03, 0.10, 0, -0.002, 0},
        {-0.05, 0, 0.01}, {
            {"left", {{{}, 0.2, 0, "root"}, {{-0.04, -0.6, -0.03}, 0.15, -0.02, "tip"}}},
            {"right", {{{}, 0.2, 0, "root"}, {{-0.04, 0.6, -0.03}, 0.15, -0.02, "tip"}}}
        }};
    direct.validate();
    std::ifstream file("examples/wing.json");
    const Aircraft loaded = load_aircraft(file);
    const Settings settings{loaded.body};
    const auto& b = settings.aircraft;
    const auto& d = direct.body;
    assert(b.mass_kg == d.mass_kg && b.xx == d.xx && b.yy == d.yy && b.zz == d.zz);
    assert(b.xy == d.xy && b.xz == d.xz && b.yz == d.yz);
    const Body origin = loaded.relative_to_cg({});
    assert(origin.forward == -direct.cg_m.forward && origin.right == -direct.cg_m.right &&
           origin.down == -direct.cg_m.down);
    assert(loaded.name == direct.name && loaded.surfaces.size() == 2);
    for (unsigned i = 0; i < 2; ++i) {
        const auto& surface = loaded.surfaces[i];
        assert(surface.id == direct.surfaces[i].id && surface.stations.size() == 2);
        for (unsigned j = 0; j < 2; ++j) {
            const auto& a = surface.stations[j];
            const auto& e = direct.surfaces[i].stations[j];
            assert(a.chord_m == e.chord_m && a.incidence_rad == e.incidence_rad && a.polar_id == e.polar_id);
            assert(a.leading_edge_m.forward == e.leading_edge_m.forward &&
                   a.leading_edge_m.right == e.leading_edge_m.right &&
                   a.leading_edge_m.down == e.leading_edge_m.down);
        }
    }

    std::ifstream source("examples/wing.json");
    std::ostringstream data;
    data << source.rdbuf();
    auto reject = [&](std::string key, std::string replacement) {
        auto text = data.str();
        text.replace(text.find(key), key.size(), replacement);
        std::istringstream input(text);
        try { (void)load_aircraft(input); }
        catch (const std::invalid_argument&) { return; }
        assert(false);
    };
    reject("{", "!");
    reject("{", R"({"version":1,)");
    reject("version\": 1", "version\": 2");
    reject("1.2", "-1");
    reject("0.10", "0.50");
    reject("-0.002", "0.2");
    reject("0.01]", "0.01,0]");
    reject("right", "left");
    reject("0.15", "false");
    reject("0.15", "0");
    reject("-0.6, -0.03", "0, 0");
}
