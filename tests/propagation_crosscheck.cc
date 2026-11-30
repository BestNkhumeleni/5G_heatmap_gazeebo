// Standalone cross-check of the HeatmapPlugin propagation models.
//
// Needs only ignition-math6 (no Gazebo). Reads obstacle / gNB / point tables (CSV), evaluates
// the requested models through GnbReceivedPowerDbm() - the same per-gNB code path the plugin
// uses - and writes the plugin's batch-query CSV format. tests/crosscheck.py compares the
// output with validation/offline_models.py.
//
//   propagation_crosscheck --obstacles obs.csv --gnbs gnbs.csv --points pts.csv --out out.csv
//       [--models free_space,3gpp_umi,3gpp_uma,ray_tracing,hybrid,3gpp_rma]
//       [--wall-loss 15] [--gamma 0.7] [--rx-gain 0] [--max-reflections 1]
//       [--strict 0|1] [--materials 0|1] [--rma-h 5] [--rma-w 20]
//
//   obs.csv : name,cx,cy,cz,sx,sy,sz,pen_db,gamma
//   gnbs.csv: id,name,x,y,z,tx_dbm,gain_dbi,freq_hz,enabled,pattern,boresight_deg,hpbw_deg,
//             max_atten_db,downtilt_deg,vbw_deg
//   pts.csv : point_id,x,y,rx_h
//
//   propagation_crosscheck --materials-in looks.csv --materials-out mats.csv
//   looks.csv: r,g,b,opacity,specular,freq_hz   ->  mats.csv: name,pen_db,gamma

#include "heatmap_plugin/PropagationModels.hh"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using heatmap_plugin::AntennaPattern;
using heatmap_plugin::Obstacle;
using heatmap_plugin::PropagationConfig;
using heatmap_plugin::PropagationModel;

namespace
{
std::vector<std::string> Split(const std::string &_line)
{
    std::vector<std::string> out;
    std::string item;
    std::istringstream iss(_line);
    while (std::getline(iss, item, ','))
        out.push_back(item);
    return out;
}

std::vector<std::vector<std::string>> ReadTable(const std::string &_path)
{
    std::ifstream in(_path);
    if (!in)
        throw std::runtime_error("cannot open " + _path);
    std::vector<std::vector<std::string>> rows;
    std::string line;
    std::getline(in, line);  // header
    while (std::getline(in, line))
    {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!line.empty()) rows.push_back(Split(line));
    }
    return rows;
}

struct Gnb
{
    int id{0};
    std::string name;
    ignition::math::Vector3d pos;
    double tx{0}, gain{0}, freq{3.5e9};
    bool enabled{true};
    AntennaPattern pattern;
};
}  // namespace

int main(int argc, char **argv)
{
    std::map<std::string, std::string> a{
        {"--models", "free_space,3gpp_umi,3gpp_uma,ray_tracing,hybrid,3gpp_rma"},
        {"--wall-loss", "15"}, {"--gamma", "0.7"}, {"--rx-gain", "0"},
        {"--max-reflections", "1"}, {"--strict", "0"}, {"--materials", "0"},
        {"--rma-h", "5"}, {"--rma-w", "20"}};
    for (int i = 1; i + 1 < argc; i += 2)
        a[argv[i]] = argv[i + 1];

    // Mode 2: material mapping table  (r,g,b,opacity,specular,freq_hz -> name,pen_db,gamma)
    if (a.count("--materials-in") && a.count("--materials-out"))
    {
        try
        {
            std::ofstream out(a["--materials-out"]);
            out << "name,pen_db,gamma\n";
            char buf[96];
            for (const auto &r : ReadTable(a["--materials-in"]))
            {
                const auto m = heatmap_plugin::MaterialFromAppearance(
                    std::stod(r.at(0)), std::stod(r.at(1)), std::stod(r.at(2)), std::stod(r.at(3)),
                    std::stod(r.at(4)), std::stod(r.at(5)));
                std::snprintf(buf, sizeof(buf), "%.9f,%.9f", m.penetrationLoss_dB, m.reflectionCoeff);
                out << m.name << ',' << buf << '\n';
            }
        }
        catch (const std::exception &e)
        {
            std::cerr << "error: " << e.what() << "\n";
            return 1;
        }
        return 0;
    }

    for (const char *req : {"--obstacles", "--gnbs", "--points", "--out"})
    {
        if (!a.count(req))
        {
            std::cerr << "missing " << req << "\n";
            return 2;
        }
    }

    try
    {
        std::vector<Obstacle> obstacles;
        for (const auto &r : ReadTable(a["--obstacles"]))
        {
            Obstacle o;
            o.name = r.at(0);
            o.position = {std::stod(r.at(1)), std::stod(r.at(2)), std::stod(r.at(3))};
            o.size = {std::stod(r.at(4)), std::stod(r.at(5)), std::stod(r.at(6))};
            o.bbox = ignition::math::AxisAlignedBox(o.position - o.size / 2.0,
                                                    o.position + o.size / 2.0);
            o.material.penetrationLoss_dB = std::stod(r.at(7));
            o.material.reflectionCoeff = std::stod(r.at(8));
            obstacles.push_back(o);
        }

        std::vector<Gnb> gnbs;
        for (const auto &r : ReadTable(a["--gnbs"]))
        {
            Gnb g;
            g.id = std::stoi(r.at(0));
            g.name = r.at(1);
            g.pos = {std::stod(r.at(2)), std::stod(r.at(3)), std::stod(r.at(4))};
            g.tx = std::stod(r.at(5));
            g.gain = std::stod(r.at(6));
            g.freq = std::stod(r.at(7));
            g.enabled = r.at(8) == "1";
            g.pattern.enabled = r.at(9) == "1";
            g.pattern.boresightDeg = std::stod(r.at(10));
            g.pattern.hpbwDeg = std::stod(r.at(11));
            g.pattern.maxAttenDb = std::stod(r.at(12));
            g.pattern.downtiltDeg = std::stod(r.at(13));
            g.pattern.vbwDeg = std::stod(r.at(14));
            gnbs.push_back(g);
        }

        PropagationConfig base;
        base.includeShadowing = false;
        base.defaultMaterial.penetrationLoss_dB = std::stod(a["--wall-loss"]);
        base.defaultMaterial.reflectionCoeff = std::stod(a["--gamma"]);
        base.rxAntennaGainDbi = std::stod(a["--rx-gain"]);
        base.maxReflections = std::stoi(a["--max-reflections"]);
        base.strictReflections = a["--strict"] == "1";
        base.useObstacleMaterials = a["--materials"] == "1";
        base.rmaAvgBuildingHeightM = std::stod(a["--rma-h"]);
        base.rmaStreetWidthM = std::stod(a["--rma-w"]);

        const auto points = ReadTable(a["--points"]);
        std::ofstream out(a["--out"]);
        out << "point_id,x,y,rx_h,model,gnb_name,signal_dbm,is_best\n";
        char buf[64];
        for (const auto &modelName : Split(a["--models"]))
        {
            PropagationModel type;
            if (!heatmap_plugin::ParsePropagationModelName(modelName, type))
                throw std::runtime_error("unknown model " + modelName);
            auto model = heatmap_plugin::PropagationModelFactory::Create(type);
            for (const auto &p : points)
            {
                PropagationConfig cfg = base;
                cfg.model = type;
                cfg.rxHeightM = std::stod(p.at(3));
                const ignition::math::Vector3d rx(std::stod(p.at(1)), std::stod(p.at(2)), cfg.rxHeightM);
                // same best-server rule as HeatmapPlugin::CalculateSignalAtPoint
                double best = -200.0;
                int bestId = -1;
                std::vector<std::pair<const Gnb *, double>> sig;
                for (const auto &g : gnbs)
                {
                    if (!g.enabled) continue;
                    const double s = heatmap_plugin::GnbReceivedPowerDbm(
                        *model, g.pos, g.tx, g.gain, g.freq, g.pattern, rx, obstacles, cfg);
                    sig.emplace_back(&g, s);
                    if (s > best)
                    {
                        best = s;
                        bestId = g.id;
                    }
                }
                for (const auto &[g, s] : sig)
                {
                    std::snprintf(buf, sizeof(buf), "%.9f", s);
                    out << p.at(0) << ',' << p.at(1) << ',' << p.at(2) << ',' << p.at(3) << ','
                        << modelName << ',' << g->name << ',' << buf << ','
                        << (g->id == bestId ? 1 : 0) << '\n';
                }
            }
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
