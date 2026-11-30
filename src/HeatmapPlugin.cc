#include "heatmap_plugin/HeatmapPlugin.hh"

#include <ignition/plugin/Register.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/gazebo/components/Visual.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Static.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Material.hh>
#include <ignition/gazebo/components/Transparency.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/msgs/image.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/msgs/vector3d.pb.h>
#include <ignition/msgs/vector2d.pb.h>
#include <ignition/msgs/double.pb.h>
#include <ignition/msgs/int32.pb.h>
#include <ignition/msgs/empty.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/common/Console.hh>
#include <sdf/Geometry.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <cmath>
#include <algorithm>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <stdexcept>
#include <unordered_map>

using namespace heatmap_plugin;
using namespace ignition;
using namespace ignition::gazebo;

namespace
{
/// Appearance of a visual, used for the SDF -> RF material mapping
struct VisualLook
{
    double r{0.5}, g{0.5}, b{0.5}, a{1.0}, specular{0.0}, transparency{0.0};
};

std::string PoseKey(Entity _link, const math::Vector3d &_p)
{
    return std::to_string(_link) + ":" + std::to_string(std::llround(_p.X() * 100.0)) + ":" +
           std::to_string(std::llround(_p.Y() * 100.0)) + ":" +
           std::to_string(std::llround(_p.Z() * 100.0));
}

std::string Trim(const std::string &_s)
{
    const auto b = _s.find_first_not_of(" \t\r\n\"");
    if (b == std::string::npos) return "";
    const auto e = _s.find_last_not_of(" \t\r\n\"");
    return _s.substr(b, e - b + 1);
}

std::vector<std::string> SplitCsv(const std::string &_line, char _sep = ',')
{
    std::vector<std::string> out;
    std::string item;
    std::istringstream iss(_line);
    while (std::getline(iss, item, _sep))
        out.push_back(Trim(item));
    return out;
}
}  // namespace

HeatmapPlugin::~HeatmapPlugin()
{
    running = false;
    if (worker.joinable())
        worker.join();
    if (batchThread.joinable())
        batchThread.join();
}

void HeatmapPlugin::Configure(
    const Entity &/*_entity*/,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &/*_eventMgr*/)
{
    auto sdf = const_cast<sdf::Element*>(_sdf.get());
    
    // Grid parameters
    if (sdf->HasElement("grid_w"))
        gridW = sdf->Get<int>("grid_w");
    if (sdf->HasElement("grid_h"))
        gridH = sdf->Get<int>("grid_h");
    if (sdf->HasElement("cell_size"))
        cellSize = sdf->Get<double>("cell_size");
    
    viewState.baseWorldWidth = gridW * cellSize;
    viewState.baseWorldHeight = gridH * cellSize;
    
    // View parameters
    if (sdf->HasElement("view_center_x"))
        viewState.centerX = sdf->Get<double>("view_center_x");
    if (sdf->HasElement("view_center_y"))
        viewState.centerY = sdf->Get<double>("view_center_y");
    if (sdf->HasElement("initial_zoom"))
        viewState.zoomLevel = sdf->Get<double>("initial_zoom");
    if (sdf->HasElement("min_zoom"))
        viewState.minZoom = sdf->Get<double>("min_zoom");
    if (sdf->HasElement("max_zoom"))
        viewState.maxZoom = sdf->Get<double>("max_zoom");
    if (sdf->HasElement("world_width"))
        viewState.baseWorldWidth = sdf->Get<double>("world_width");
    if (sdf->HasElement("world_height"))
        viewState.baseWorldHeight = sdf->Get<double>("world_height");
    
    // Global RF parameters (defaults for all gNBs)
    if (sdf->HasElement("frequency_hz"))
        propConfig.frequencyHz = sdf->Get<double>("frequency_hz");
    if (sdf->HasElement("tx_dbm"))
        propConfig.txPowerDbm = sdf->Get<double>("tx_dbm");
    if (sdf->HasElement("tx_height"))
        propConfig.txHeightM = sdf->Get<double>("tx_height");
    if (sdf->HasElement("rx_height"))
        propConfig.rxHeightM = sdf->Get<double>("rx_height");
    if (sdf->HasElement("tx_gain_dbi"))
        propConfig.txAntennaGainDbi = sdf->Get<double>("tx_gain_dbi");
    if (sdf->HasElement("rx_gain_dbi"))
        propConfig.rxAntennaGainDbi = sdf->Get<double>("rx_gain_dbi");
    
    // Material properties
    if (sdf->HasElement("wall_loss_db"))
        propConfig.defaultMaterial.penetrationLoss_dB = sdf->Get<double>("wall_loss_db");
    if (sdf->HasElement("reflection_coeff"))
        propConfig.defaultMaterial.reflectionCoeff = sdf->Get<double>("reflection_coeff");
    
    // Propagation model selection
    std::string modelName = "3gpp_umi";
    if (sdf->HasElement("propagation_model"))
        modelName = sdf->Get<std::string>("propagation_model");
    
    {
        PropagationModel parsed;
        if (ParsePropagationModelName(modelName, parsed))
            propConfig.model = parsed;
        else
            ignwarn << "Unknown propagation_model '" << modelName << "', keeping default" << std::endl;
    }

    // ---- Opt-in model options (defaults keep the original behaviour) ----
    if (sdf->HasElement("rt_strict_reflections"))
        propConfig.strictReflections = sdf->Get<bool>("rt_strict_reflections");
    if (sdf->HasElement("use_sdf_materials"))
        propConfig.useObstacleMaterials = sdf->Get<bool>("use_sdf_materials");
    if (sdf->HasElement("material_loss_concrete_db"))
        materialMapping.concreteDb = sdf->Get<double>("material_loss_concrete_db");
    if (sdf->HasElement("material_loss_glass_db"))
        materialMapping.glassDb = sdf->Get<double>("material_loss_glass_db");
    if (sdf->HasElement("material_loss_wood_db"))
        materialMapping.woodDb = sdf->Get<double>("material_loss_wood_db");
    if (sdf->HasElement("material_loss_metal_db"))
        materialMapping.metalDb = sdf->Get<double>("material_loss_metal_db");
    if (sdf->HasElement("material_loss_vegetation_db"))
        materialMapping.vegetationDb = sdf->Get<double>("material_loss_vegetation_db");
    if (sdf->HasElement("rma_avg_building_height"))
        propConfig.rmaAvgBuildingHeightM = sdf->Get<double>("rma_avg_building_height");
    if (sdf->HasElement("rma_street_width"))
        propConfig.rmaStreetWidthM = sdf->Get<double>("rma_street_width");

    // Sector antenna pattern defaults (a gNB only gets a pattern if it has a boresight)
    AntennaPattern patternDefaults;
    if (sdf->HasElement("sector_hpbw_deg"))
        patternDefaults.hpbwDeg = sdf->Get<double>("sector_hpbw_deg");
    if (sdf->HasElement("sector_max_atten_db"))
        patternDefaults.maxAttenDb = sdf->Get<double>("sector_max_atten_db");
    if (sdf->HasElement("sector_downtilt_deg"))
        patternDefaults.downtiltDeg = sdf->Get<double>("sector_downtilt_deg");
    if (sdf->HasElement("sector_vbw_deg"))
        patternDefaults.vbwDeg = sdf->Get<double>("sector_vbw_deg");
    auto readPattern = [&](const std::string &_prefix, AntennaPattern &_pat)
    {
        _pat = patternDefaults;
        if (sdf->HasElement(_prefix + "boresight_deg"))
        {
            _pat.enabled = true;
            _pat.boresightDeg = sdf->Get<double>(_prefix + "boresight_deg");
        }
        if (sdf->HasElement(_prefix + "hpbw_deg"))
            _pat.hpbwDeg = sdf->Get<double>(_prefix + "hpbw_deg");
        if (sdf->HasElement(_prefix + "max_atten_db"))
            _pat.maxAttenDb = sdf->Get<double>(_prefix + "max_atten_db");
        if (sdf->HasElement(_prefix + "downtilt_deg"))
            _pat.downtiltDeg = sdf->Get<double>(_prefix + "downtilt_deg");
        if (sdf->HasElement(_prefix + "vbw_deg"))
            _pat.vbwDeg = sdf->Get<double>(_prefix + "vbw_deg");
    };

    // Shadowing
    if (sdf->HasElement("include_shadowing"))
        propConfig.includeShadowing = sdf->Get<bool>("include_shadowing");
    if (sdf->HasElement("shadowing_std_los"))
        propConfig.shadowingStdLos_dB = sdf->Get<double>("shadowing_std_los");
    if (sdf->HasElement("shadowing_std_nlos"))
        propConfig.shadowingStdNlos_dB = sdf->Get<double>("shadowing_std_nlos");
    
    // Ray tracing specific
    if (sdf->HasElement("max_reflections"))
        propConfig.maxReflections = sdf->Get<int>("max_reflections");
    if (sdf->HasElement("max_diffractions"))
        propConfig.maxDiffractions = sdf->Get<int>("max_diffractions");
    
    // Signal combination mode
    if (sdf->HasElement("combine_mode"))
    {
        std::string mode = sdf->Get<std::string>("combine_mode");
        if (mode == "best_server" || mode == "best")
            combineMode = SignalCombineMode::BEST_SERVER;
        else if (mode == "sum_power" || mode == "sum")
            combineMode = SignalCombineMode::SUM_POWER;
        else if (mode == "interference" || mode == "sinr")
            combineMode = SignalCombineMode::INTERFERENCE;
    }
    
    // Interactive features
    if (sdf->HasElement("enable_click_query"))
        enableClickQuery = sdf->Get<bool>("enable_click_query");

    // ========================================================================
    // Parse gNB configurations - OPTION B: Indexed parameter naming
    // ========================================================================
    
    // Method 1: Legacy single gNB support (gnb_pose)
    if (sdf->HasElement("gnb_pose"))
    {
        GnbConfig gnb;
        gnb.id = GetNextGnbId();
        gnb.name = "gNB_" + std::to_string(gnb.id);
        auto pose = sdf->Get<math::Pose3d>("gnb_pose");
        gnb.position = pose.Pos();
        gnb.txPowerDbm = propConfig.txPowerDbm;
        gnb.txGainDbi = propConfig.txAntennaGainDbi;
        gnb.frequencyHz = propConfig.frequencyHz;
        readPattern("gnb_", gnb.pattern);
        gnbConfigs.push_back(gnb);
        
        ignmsg << "Loaded legacy gNB from gnb_pose at (" 
               << gnb.position.X() << ", " << gnb.position.Y() << ", " 
               << gnb.position.Z() << ")" << std::endl;
    }
    
    // Method 2: Indexed gNB configuration (gnb_0_pose, gnb_1_pose, etc.)
    // This approach uses standard SDF element names that don't require schema changes
    int gnbCount = 0;
    if (sdf->HasElement("gnb_count"))
    {
        gnbCount = sdf->Get<int>("gnb_count");
    }
    else
    {
        // Auto-detect by checking for gnb_N_pose elements
        for (int i = 0; i < 20; ++i)  // Support up to 20 gNBs
        {
            std::string poseName = "gnb_" + std::to_string(i) + "_pose";
            if (sdf->HasElement(poseName))
                gnbCount = i + 1;
            else
                break;
        }
    }
    
    for (int i = 0; i < gnbCount; ++i)
    {
        std::string prefix = "gnb_" + std::to_string(i) + "_";
        std::string poseName = prefix + "pose";
        
        if (!sdf->HasElement(poseName))
        {
            ignwarn << "gNB " << i << " missing pose element (" << poseName 
                    << "), skipping" << std::endl;
            continue;
        }
        
        GnbConfig gnb;
        gnb.id = GetNextGnbId();
        
        // Parse pose
        auto pose = sdf->Get<math::Pose3d>(poseName);
        gnb.position = pose.Pos();
        
        // Parse optional name
        std::string nameElem = prefix + "name";
        if (sdf->HasElement(nameElem))
            gnb.name = sdf->Get<std::string>(nameElem);
        else
            gnb.name = "gNB_" + std::to_string(gnb.id);
        
        // Parse optional tx_power
        std::string powerElem = prefix + "tx_power";
        if (sdf->HasElement(powerElem))
            gnb.txPowerDbm = sdf->Get<double>(powerElem);
        else
            gnb.txPowerDbm = propConfig.txPowerDbm;
        
        // Parse optional tx_gain
        std::string gainElem = prefix + "tx_gain";
        if (sdf->HasElement(gainElem))
            gnb.txGainDbi = sdf->Get<double>(gainElem);
        else
            gnb.txGainDbi = propConfig.txAntennaGainDbi;
        
        // Parse optional frequency
        std::string freqElem = prefix + "frequency";
        if (sdf->HasElement(freqElem))
            gnb.frequencyHz = sdf->Get<double>(freqElem);
        else
            gnb.frequencyHz = propConfig.frequencyHz;
        
        // Parse optional enabled flag
        std::string enabledElem = prefix + "enabled";
        if (sdf->HasElement(enabledElem))
            gnb.enabled = sdf->Get<bool>(enabledElem);
        else
            gnb.enabled = true;

        // Optional sector pattern: gnb_N_boresight_deg (+ hpbw_deg, max_atten_db, ...)
        readPattern(prefix, gnb.pattern);
        
        gnbConfigs.push_back(gnb);
        
        ignmsg << "Loaded indexed gNB [" << gnb.id << "] '" << gnb.name 
               << "' at (" << gnb.position.X() << ", " << gnb.position.Y() 
               << ", " << gnb.position.Z() << ") power=" << gnb.txPowerDbm 
               << " dBm" << std::endl;
    }
    
    // If no gNBs configured at all, add a default one
    if (gnbConfigs.empty())
    {
        GnbConfig defaultGnb;
        defaultGnb.id = GetNextGnbId();
        defaultGnb.name = "gNB_0";
        defaultGnb.position = math::Vector3d(0, 0, propConfig.txHeightM);
        defaultGnb.txPowerDbm = propConfig.txPowerDbm;
        defaultGnb.txGainDbi = propConfig.txAntennaGainDbi;
        defaultGnb.frequencyHz = propConfig.frequencyHz;
        gnbConfigs.push_back(defaultGnb);
        
        ignmsg << "No gNBs configured, using default at origin" << std::endl;
    }

    // Initialize propagation model
    propModel = PropagationModelFactory::Create(propConfig.model);

    // Initialize pixel buffers
    pixels.assign(gridW * gridH, -200.0f);
    bestServerMap.assign(gridW * gridH, -1);

    // Setup publishers
    heatmapPub = node.Advertise<msgs::Image>("/gnb/heatmap");
    statusPub = node.Advertise<msgs::StringMsg>("/gnb/heatmap/status");
    clickInfoPub = node.Advertise<msgs::StringMsg>("/gnb/heatmap/click_info");
    queryResultPub = node.Advertise<msgs::StringMsg>("/gnb/heatmap/query_result");
    viewInfoPub = node.Advertise<msgs::StringMsg>("/gnb/heatmap/view_info");
    gnbListPub = node.Advertise<msgs::StringMsg>("/gnb/heatmap/gnb_list");
    bestServerPub = node.Advertise<msgs::Image>("/gnb/heatmap/best_server");
    queryFileDonePub = node.Advertise<msgs::StringMsg>("/gnb/heatmap/query_file_done");

    // Setup subscribers - model/config
    node.Subscribe("/gnb/heatmap/set_model", &HeatmapPlugin::OnModelChangeRequest, this);
    node.Subscribe("/gnb/heatmap/config", &HeatmapPlugin::OnConfigUpdate, this);
    node.Subscribe("/gnb/heatmap/set_combine_mode", &HeatmapPlugin::OnCombineModeChange, this);
    
    // Legacy single gNB (moves gNB 0)
    node.Subscribe("/gnb/heatmap/set_position", &HeatmapPlugin::OnGnbPoseChange, this);
    node.Subscribe("/gnb/heatmap/query_position", &HeatmapPlugin::OnMouseClick, this);
    node.Subscribe("/gnb/heatmap/query_file", &HeatmapPlugin::OnQueryFile, this);
    
    // Multi-gNB management
    node.Subscribe("/gnb/heatmap/add_gnb", &HeatmapPlugin::OnAddGnb, this);
    node.Subscribe("/gnb/heatmap/remove_gnb", &HeatmapPlugin::OnRemoveGnb, this);
    node.Subscribe("/gnb/heatmap/update_gnb", &HeatmapPlugin::OnUpdateGnb, this);
    node.Subscribe("/gnb/heatmap/move_gnb", &HeatmapPlugin::OnMoveGnb, this);
    node.Subscribe("/gnb/heatmap/enable_gnb", &HeatmapPlugin::OnEnableGnb, this);
    node.Subscribe("/gnb/heatmap/disable_gnb", &HeatmapPlugin::OnDisableGnb, this);
    node.Subscribe("/gnb/heatmap/list_gnbs", &HeatmapPlugin::OnListGnbs, this);
    
    // View control subscribers
    node.Subscribe("/gnb/heatmap/zoom", &HeatmapPlugin::OnZoom, this);
    node.Subscribe("/gnb/heatmap/pan", &HeatmapPlugin::OnPan, this);
    node.Subscribe("/gnb/heatmap/set_view", &HeatmapPlugin::OnSetView, this);
    node.Subscribe("/gnb/heatmap/reset_view", &HeatmapPlugin::OnResetView, this);
    node.Subscribe("/gnb/heatmap/center_on_gnb", &HeatmapPlugin::OnCenterOnGnb, this);

    ignmsg << "=== HeatmapPlugin Configuration (Multi-gNB) ===" << std::endl;
    ignmsg << "  Output Resolution: " << gridW << "x" << gridH << std::endl;
    ignmsg << "  Base World Size: " << viewState.baseWorldWidth << "x" 
           << viewState.baseWorldHeight << " m" << std::endl;
    ignmsg << "  Propagation Model: " << propModel->GetName() << std::endl;
    ignmsg << "  Signal Combine Mode: " << 
        (combineMode == SignalCombineMode::BEST_SERVER ? "Best Server" :
         combineMode == SignalCombineMode::SUM_POWER ? "Sum Power" : "SINR") << std::endl;
    ignmsg << "  Strict RT reflections: " << (propConfig.strictReflections ? "on" : "off")
           << ", SDF materials: " << (propConfig.useObstacleMaterials ? "on" : "off") << std::endl;
    ignmsg << "  Number of gNBs: " << gnbConfigs.size() << std::endl;
    for (const auto& gnb : gnbConfigs)
    {
        ignmsg << "    [" << gnb.id << "] " << gnb.name << " at (" 
               << gnb.position.X() << ", " << gnb.position.Y() << ", " 
               << gnb.position.Z() << ") " << gnb.txPowerDbm << " dBm"
               << (gnb.enabled ? "" : " [disabled]") << std::endl;
    }
    ignmsg << "===============================" << std::endl;
    ignmsg << "Multi-gNB control topics:" << std::endl;
    ignmsg << "  /gnb/heatmap/add_gnb - Add gNB (Pose: x,y,z position)" << std::endl;
    ignmsg << "  /gnb/heatmap/remove_gnb - Remove gNB by ID (Int32)" << std::endl;
    ignmsg << "  /gnb/heatmap/move_gnb - Move gNB (Pose with name=ID)" << std::endl;
    ignmsg << "  /gnb/heatmap/update_gnb - Update gNB params (StringMsg)" << std::endl;
    ignmsg << "  /gnb/heatmap/enable_gnb - Enable gNB by ID" << std::endl;
    ignmsg << "  /gnb/heatmap/disable_gnb - Disable gNB by ID" << std::endl;
    ignmsg << "  /gnb/heatmap/list_gnbs - List all gNBs" << std::endl;
    ignmsg << "  /gnb/heatmap/set_combine_mode - best_server/sum_power/sinr" << std::endl;
    ignmsg << "  /gnb/heatmap/query_file - batch query \"in=pts.csv;out=res.csv;models=a,b\"" << std::endl;

    UpdateObstacles(_ecm);

    running = true;
    worker = std::thread(&HeatmapPlugin::WorkerLoop, this);
}

int HeatmapPlugin::GetNextGnbId()
{
    return nextGnbId++;
}

// ============================================================================
// Multi-gNB Management
// ============================================================================

void HeatmapPlugin::OnAddGnb(const msgs::Pose &_msg)
{
    GnbConfig gnb;
    {
        std::lock_guard<std::mutex> lock(gnbMutex);
        gnb.id = GetNextGnbId();
    }
    
    gnb.name = _msg.name().empty() ? "gNB_" + std::to_string(gnb.id) : _msg.name();
    gnb.position = math::Vector3d(_msg.position().x(), _msg.position().y(), _msg.position().z());
    
    // Use defaults from propConfig
    gnb.txPowerDbm = propConfig.txPowerDbm;
    gnb.txGainDbi = propConfig.txAntennaGainDbi;
    gnb.frequencyHz = propConfig.frequencyHz;
    gnb.enabled = true;
    
    {
        std::lock_guard<std::mutex> lock(gnbMutex);
        gnbConfigs.push_back(gnb);
    }
    
    needsRecalculation = true;
    ignmsg << "Added gNB [" << gnb.id << "] '" << gnb.name << "' at (" 
           << gnb.position.X() << ", " << gnb.position.Y() << ", " 
           << gnb.position.Z() << ")" << std::endl;
    
    PublishGnbList();
}

void HeatmapPlugin::OnRemoveGnb(const msgs::Int32 &_msg)
{
    int idToRemove = _msg.data();
    bool found = false;
    std::string name;
    
    // Scope the lock - must release BEFORE calling PublishGnbList
    // to avoid deadlock (PublishGnbList also acquires gnbMutex)
    {
        std::lock_guard<std::mutex> lock(gnbMutex);
        
        auto it = std::find_if(gnbConfigs.begin(), gnbConfigs.end(),
            [idToRemove](const GnbConfig& g) { return g.id == idToRemove; });
        
        if (it != gnbConfigs.end())
        {
            name = it->name;
            gnbConfigs.erase(it);
            found = true;
        }
    }
    // Lock is released here when the scope ends
    
    if (found)
    {
        needsRecalculation = true;
        ignmsg << "Removed gNB [" << idToRemove << "] '" << name << "'" << std::endl;
        PublishGnbList();  // Now safe to call - lock is released
    }
    else
    {
        ignwarn << "gNB with ID " << idToRemove << " not found" << std::endl;
    }
}

void HeatmapPlugin::OnMoveGnb(const msgs::Pose &_msg)
{
    // Use pose.name as string ID, or position.w as numeric ID
    int targetId = -1;
    
    if (!_msg.name().empty())
    {
        try { targetId = std::stoi(_msg.name()); }
        catch (...) { targetId = 0; }  // Default to first gNB
    }
    else
    {
        targetId = static_cast<int>(_msg.orientation().w());
    }
    
    std::lock_guard<std::mutex> lock(gnbMutex);
    
    for (auto& gnb : gnbConfigs)
    {
        if (gnb.id == targetId)
        {
            gnb.position = math::Vector3d(
                _msg.position().x(), _msg.position().y(), _msg.position().z());
            needsRecalculation = true;
            ignmsg << "Moved gNB [" << gnb.id << "] to (" << gnb.position.X() 
                   << ", " << gnb.position.Y() << ", " << gnb.position.Z() << ")" << std::endl;
            return;
        }
    }
    
    ignwarn << "gNB with ID " << targetId << " not found for move" << std::endl;
}

void HeatmapPlugin::OnUpdateGnb(const msgs::StringMsg &_msg)
{
    // Format: "id=0;tx_power=35;tx_gain=10;frequency=3.5e9;name=NewName"
    std::istringstream iss(_msg.data());
    std::string token;
    
    int targetId = -1;
    std::map<std::string, std::string> params;
    
    while (std::getline(iss, token, ';'))
    {
        auto pos = token.find('=');
        if (pos == std::string::npos) continue;
        
        std::string key = token.substr(0, pos);
        std::string value = token.substr(pos + 1);
        
        if (key == "id")
            targetId = std::stoi(value);
        else
            params[key] = value;
    }
    
    if (targetId < 0)
    {
        ignwarn << "No gNB ID specified in update" << std::endl;
        return;
    }
    
    std::lock_guard<std::mutex> lock(gnbMutex);
    
    for (auto& gnb : gnbConfigs)
    {
        if (gnb.id == targetId)
        {
            for (const auto& [key, value] : params)
            {
                try
                {
                    if (key == "tx_power")
                        gnb.txPowerDbm = std::stod(value);
                    else if (key == "tx_gain")
                        gnb.txGainDbi = std::stod(value);
                    else if (key == "frequency")
                        gnb.frequencyHz = std::stod(value);
                    else if (key == "name")
                        gnb.name = value;
                    else if (key == "enabled")
                        gnb.enabled = (value == "true" || value == "1");
                    else if (key == "boresight")
                    {
                        gnb.pattern.enabled = true;
                        gnb.pattern.boresightDeg = std::stod(value);
                    }
                    else if (key == "hpbw")
                        gnb.pattern.hpbwDeg = std::stod(value);
                    else if (key == "max_atten")
                        gnb.pattern.maxAttenDb = std::stod(value);
                    else if (key == "downtilt")
                        gnb.pattern.downtiltDeg = std::stod(value);
                    else if (key == "vbw")
                        gnb.pattern.vbwDeg = std::stod(value);
                    else if (key == "omni")
                        gnb.pattern.enabled = !(value == "true" || value == "1");
                    
                    ignmsg << "Updated gNB [" << targetId << "] " << key << " = " << value << std::endl;
                }
                catch (const std::exception& e)
                {
                    ignwarn << "Failed to parse " << key << ": " << e.what() << std::endl;
                }
            }
            needsRecalculation = true;
            return;
        }
    }
    
    ignwarn << "gNB with ID " << targetId << " not found" << std::endl;
}

void HeatmapPlugin::OnEnableGnb(const msgs::Int32 &_msg)
{
    int targetId = _msg.data();
    std::lock_guard<std::mutex> lock(gnbMutex);
    
    for (auto& gnb : gnbConfigs)
    {
        if (gnb.id == targetId)
        {
            gnb.enabled = true;
            needsRecalculation = true;
            ignmsg << "Enabled gNB [" << targetId << "]" << std::endl;
            return;
        }
    }
    ignwarn << "gNB with ID " << targetId << " not found" << std::endl;
}

void HeatmapPlugin::OnDisableGnb(const msgs::Int32 &_msg)
{
    int targetId = _msg.data();
    std::lock_guard<std::mutex> lock(gnbMutex);
    
    for (auto& gnb : gnbConfigs)
    {
        if (gnb.id == targetId)
        {
            gnb.enabled = false;
            needsRecalculation = true;
            ignmsg << "Disabled gNB [" << targetId << "]" << std::endl;
            return;
        }
    }
    ignwarn << "gNB with ID " << targetId << " not found" << std::endl;
}

void HeatmapPlugin::OnListGnbs(const msgs::Empty &/*_msg*/)
{
    PublishGnbList();
}

void HeatmapPlugin::PublishGnbList()
{
    std::ostringstream oss;
    
    std::lock_guard<std::mutex> lock(gnbMutex);
    
    oss << "gnb_count=" << gnbConfigs.size() << ";";
    
    for (const auto& gnb : gnbConfigs)
    {
        oss << "gnb[" << gnb.id << "]={name=" << gnb.name
            << ",x=" << gnb.position.X()
            << ",y=" << gnb.position.Y()
            << ",z=" << gnb.position.Z()
            << ",power=" << gnb.txPowerDbm
            << ",gain=" << gnb.txGainDbi
            << ",freq=" << gnb.frequencyHz
            << ",enabled=" << (gnb.enabled ? "true" : "false")
            << "};";
    }
    
    msgs::StringMsg msg;
    msg.set_data(oss.str());
    gnbListPub.Publish(msg);
}

void HeatmapPlugin::OnCombineModeChange(const msgs::StringMsg &_msg)
{
    std::string mode = _msg.data();
    
    if (mode == "best_server" || mode == "best")
        combineMode = SignalCombineMode::BEST_SERVER;
    else if (mode == "sum_power" || mode == "sum")
        combineMode = SignalCombineMode::SUM_POWER;
    else if (mode == "interference" || mode == "sinr")
        combineMode = SignalCombineMode::INTERFERENCE;
    else
    {
        ignwarn << "Unknown combine mode: " << mode << std::endl;
        return;
    }
    
    needsRecalculation = true;
    ignmsg << "Signal combine mode changed to: " << mode << std::endl;
}

// ============================================================================
// Legacy Single-gNB Handlers (operate on gNB 0)
// ============================================================================

void HeatmapPlugin::OnGnbPoseChange(const msgs::Pose &_msg)
{
    math::Vector3d newPos(_msg.position().x(), _msg.position().y(), _msg.position().z());
    
    std::lock_guard<std::mutex> lock(gnbMutex);
    
    if (!gnbConfigs.empty())
    {
        gnbConfigs[0].position = newPos;
        needsRecalculation = true;
        ignmsg << "gNB [0] position updated to: (" << newPos.X() << ", " 
               << newPos.Y() << ", " << newPos.Z() << ")" << std::endl;
    }
}

// ============================================================================
// Signal Calculation
// ============================================================================

SignalResult HeatmapPlugin::CalculateSignalAtPoint(
    const ignition::math::Vector3d &rxPos,
    const std::vector<GnbConfig> &gnbs,
    const std::vector<Obstacle> &obstacles,
    const PropagationConfig &config,
    IPropagationModel *model)
{
    SignalResult result;
    result.bestSignalDbm = -200.0;
    result.bestGnbId = -1;
    
    double totalLinearPower = 0.0;
    double noiseFloor = -100.0;  // dBm
    
    for (const auto& gnb : gnbs)
    {
        if (!gnb.enabled) continue;
        
        // Per-gNB power/gain/frequency/height (+ optional sector pattern)
        double signalDbm = GnbReceivedPowerDbm(*model, gnb.position, gnb.txPowerDbm,
            gnb.txGainDbi, gnb.frequencyHz, gnb.pattern, rxPos, obstacles, config);
        
        result.allSignals.push_back({gnb.id, signalDbm});
        
        // Track best server
        if (signalDbm > result.bestSignalDbm)
        {
            result.bestSignalDbm = signalDbm;
            result.bestGnbId = gnb.id;
        }
        
        // Accumulate linear power
        totalLinearPower += std::pow(10.0, signalDbm / 10.0);
    }
    
    // Total power (sum)
    if (totalLinearPower > 0)
        result.totalPowerDbm = 10.0 * std::log10(totalLinearPower);
    else
        result.totalPowerDbm = -200.0;
    
    // Calculate SINR (best signal vs interference + noise)
    if (result.bestGnbId >= 0)
    {
        double bestLinear = std::pow(10.0, result.bestSignalDbm / 10.0);
        double interferenceLinear = totalLinearPower - bestLinear;
        double noiseLinear = std::pow(10.0, noiseFloor / 10.0);
        
        if (interferenceLinear + noiseLinear > 0)
            result.sinrDb = 10.0 * std::log10(bestLinear / (interferenceLinear + noiseLinear));
        else
            result.sinrDb = 50.0;  // Very high SINR
    }
    
    return result;
}

// ============================================================================
// View Controls
// ============================================================================

void HeatmapPlugin::OnZoom(const msgs::Double &_msg)
{
    std::lock_guard<std::mutex> lock(viewMutex);
    double zoomDelta = _msg.data();
    double newZoom = viewState.zoomLevel * (1.0 + zoomDelta * 0.1);
    viewState.zoomLevel = std::clamp(newZoom, viewState.minZoom, viewState.maxZoom);
    needsRecalculation = true;
}

void HeatmapPlugin::OnPan(const msgs::Vector2d &_msg)
{
    std::lock_guard<std::mutex> lock(viewMutex);
    double panScale = 1.0 / viewState.zoomLevel;
    viewState.centerX += _msg.x() * panScale;
    viewState.centerY += _msg.y() * panScale;
    needsRecalculation = true;
}

void HeatmapPlugin::OnSetView(const msgs::Pose &_msg)
{
    std::lock_guard<std::mutex> lock(viewMutex);
    viewState.centerX = _msg.position().x();
    viewState.centerY = _msg.position().y();
    if (_msg.position().z() > 0)
        viewState.zoomLevel = std::clamp(_msg.position().z(), viewState.minZoom, viewState.maxZoom);
    needsRecalculation = true;
}

void HeatmapPlugin::OnResetView(const msgs::Empty &/*_msg*/)
{
    std::lock_guard<std::mutex> lock(viewMutex);
    viewState.centerX = 0.0;
    viewState.centerY = 0.0;
    viewState.zoomLevel = 1.0;
    needsRecalculation = true;
}

void HeatmapPlugin::OnCenterOnGnb(const msgs::Int32 &_msg)
{
    int targetId = _msg.data();
    
    std::lock_guard<std::mutex> lock1(gnbMutex);
    std::lock_guard<std::mutex> lock2(viewMutex);
    
    for (const auto& gnb : gnbConfigs)
    {
        if (gnb.id == targetId)
        {
            viewState.centerX = gnb.position.X();
            viewState.centerY = gnb.position.Y();
            needsRecalculation = true;
            ignmsg << "View centered on gNB [" << targetId << "]" << std::endl;
            return;
        }
    }
    
    // Default to first gNB if ID not found
    if (!gnbConfigs.empty())
    {
        viewState.centerX = gnbConfigs[0].position.X();
        viewState.centerY = gnbConfigs[0].position.Y();
        needsRecalculation = true;
    }
}

void HeatmapPlugin::PublishViewInfo()
{
    ViewState localView;
    {
        std::lock_guard<std::mutex> lock(viewMutex);
        localView = viewState;
    }
    
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "center_x=" << localView.centerX << ";"
        << "center_y=" << localView.centerY << ";"
        << "zoom=" << localView.zoomLevel << ";"
        << "visible_w=" << localView.GetVisibleWidth() << ";"
        << "visible_h=" << localView.GetVisibleHeight();
    
    msgs::StringMsg msg;
    msg.set_data(oss.str());
    viewInfoPub.Publish(msg);
}

// ============================================================================
// Model/Config Updates
// ============================================================================

void HeatmapPlugin::OnModelChangeRequest(const msgs::StringMsg &_msg)
{
    std::string modelName = _msg.data();
    PropagationModel newModel = propConfig.model;
    
    if (!ParsePropagationModelName(modelName, newModel))
    {
        ignwarn << "Unknown propagation model: " << modelName << std::endl;
        return;
    }
    
    {
        std::lock_guard<std::mutex> lock(modelMutex);
        propConfig.model = newModel;
        propModel = PropagationModelFactory::Create(newModel);
    }
    
    needsRecalculation = true;
    ignmsg << "Propagation model changed to: " << propModel->GetName() << std::endl;
}

void HeatmapPlugin::OnConfigUpdate(const msgs::StringMsg &_msg)
{
    std::istringstream iss(_msg.data());
    std::string token;
    
    std::lock_guard<std::mutex> lock(modelMutex);
    
    while (std::getline(iss, token, ';'))
    {
        auto pos = token.find('=');
        if (pos == std::string::npos) continue;
        
        std::string key = token.substr(0, pos);
        std::string value = token.substr(pos + 1);
        
        try
        {
            if (key == "tx_power")
                propConfig.txPowerDbm = std::stod(value);
            else if (key == "frequency")
                propConfig.frequencyHz = std::stod(value);
            else if (key == "tx_height")
                propConfig.txHeightM = std::stod(value);
            else if (key == "rx_height")
                propConfig.rxHeightM = std::stod(value);
            else if (key == "wall_loss")
                propConfig.defaultMaterial.penetrationLoss_dB = std::stod(value);
            else if (key == "reflection_coeff")
                propConfig.defaultMaterial.reflectionCoeff = std::stod(value);
            else if (key == "shadowing")
                propConfig.includeShadowing = (value == "true" || value == "1");
            else if (key == "max_reflections")
                propConfig.maxReflections = std::stoi(value);
            else if (key == "strict_reflections")
                propConfig.strictReflections = (value == "true" || value == "1" || value == "on");
            else if (key == "sdf_materials")
            {
                propConfig.useObstacleMaterials = (value == "true" || value == "1" || value == "on");
                materialsDirty = true;
            }
            else if (key == "rma_h")
                propConfig.rmaAvgBuildingHeightM = std::stod(value);
            else if (key == "rma_w")
                propConfig.rmaStreetWidthM = std::stod(value);
            
            if (key == "frequency")
                materialsDirty = true;  // material losses are frequency dependent

            ignmsg << "Config updated: " << key << " = " << value << std::endl;
        }
        catch (const std::exception& e)
        {
            ignwarn << "Failed to parse config " << key << ": " << e.what() << std::endl;
        }
    }
    
    needsRecalculation = true;
}

// ============================================================================
// Interactive Query
// ============================================================================

void HeatmapPlugin::OnMouseClick(const msgs::Vector3d &_msg)
{
    if (!enableClickQuery) return;
    math::Vector3d clickPos(_msg.x(), _msg.y(), _msg.z());
    QuerySignalAtPosition(clickPos);
}

void HeatmapPlugin::QuerySignalAtPosition(const math::Vector3d &_pos)
{
    std::vector<GnbConfig> localGnbs;
    std::vector<Obstacle> localObstacles;
    PropagationConfig localConfig;
    std::unique_ptr<IPropagationModel> localModel;
    
    {
        std::lock_guard<std::mutex> lock1(gnbMutex);
        std::lock_guard<std::mutex> lock2(obstacleMutex);
        std::lock_guard<std::mutex> lock3(modelMutex);
        localGnbs = gnbConfigs;
        localObstacles = obstacles;
        localConfig = propConfig;
        localModel = PropagationModelFactory::Create(localConfig.model);
    }
    
    math::Vector3d queryPos(_pos.X(), _pos.Y(), localConfig.rxHeightM);
    
    auto result = CalculateSignalAtPoint(queryPos, localGnbs, localObstacles, 
                                         localConfig, localModel.get());
    
    std::ostringstream detailOss;
    detailOss << std::fixed << std::setprecision(2);
    detailOss << "=== Signal Query Result ===" << std::endl;
    detailOss << "Position: (" << _pos.X() << ", " << _pos.Y() << ")" << std::endl;
    detailOss << "Best Server: gNB [" << result.bestGnbId << "]" << std::endl;
    detailOss << "Best Signal: " << result.bestSignalDbm << " dBm" << std::endl;
    detailOss << "Total Power: " << result.totalPowerDbm << " dBm" << std::endl;
    detailOss << "SINR: " << result.sinrDb << " dB" << std::endl;
    detailOss << "--- Per-gNB Signals ---" << std::endl;
    
    for (const auto& [id, signal] : result.allSignals)
    {
        auto it = std::find_if(localGnbs.begin(), localGnbs.end(),
            [id](const GnbConfig& g) { return g.id == id; });
        std::string name = (it != localGnbs.end()) ? it->name : "Unknown";
        double dist = (it != localGnbs.end()) ? it->position.Distance(queryPos) : 0;
        detailOss << "  [" << id << "] " << name << ": " << signal << " dBm"
                  << " (d=" << dist << " m)" << std::endl;
    }
    
    ignmsg << detailOss.str();
    
    msgs::StringMsg clickMsg;
    std::ostringstream clickOss;
    clickOss << std::fixed << std::setprecision(1);
    clickOss << "Pos: (" << _pos.X() << ", " << _pos.Y() << ") | "
             << "Best: gNB[" << result.bestGnbId << "] " << result.bestSignalDbm << " dBm | "
             << "SINR: " << result.sinrDb << " dB";
    clickMsg.set_data(clickOss.str());
    clickInfoPub.Publish(clickMsg);
    
    msgs::StringMsg resultMsg;
    resultMsg.set_data(detailOss.str());
    queryResultPub.Publish(resultMsg);
}

// ============================================================================
// Batch Query (CSV in -> CSV out)
// ============================================================================

void HeatmapPlugin::OnQueryFile(const msgs::StringMsg &_msg)
{
    // "in=/abs/points.csv;out=/abs/result.csv[;models=3gpp_uma,ray_tracing]"
    std::string inPath, outPath;
    std::vector<std::string> models;
    std::istringstream iss(_msg.data());
    std::string token;
    while (std::getline(iss, token, ';'))
    {
        auto pos = token.find('=');
        if (pos == std::string::npos) continue;
        const std::string key = Trim(token.substr(0, pos));
        const std::string value = Trim(token.substr(pos + 1));
        if (key == "in")
            inPath = value;
        else if (key == "out")
            outPath = value;
        else if (key == "models" || key == "model")
        {
            for (const auto &m : SplitCsv(value))
                if (!m.empty()) models.push_back(m);
        }
    }

    msgs::StringMsg reply;
    if (inPath.empty() || outPath.empty())
    {
        reply.set_data("status=error;reason=expected in=<points.csv>;out=<result.csv>");
        queryFileDonePub.Publish(reply);
        return;
    }
    if (batchRunning.exchange(true))
    {
        reply.set_data("status=busy;out=" + outPath);
        queryFileDonePub.Publish(reply);
        return;
    }
    if (batchThread.joinable())
        batchThread.join();
    batchThread = std::thread(&HeatmapPlugin::RunBatchQuery, this, inPath, outPath, models);
}

void HeatmapPlugin::RunBatchQuery(std::string _inPath, std::string _outPath,
                                  std::vector<std::string> _models)
{
    const auto t0 = std::chrono::steady_clock::now();
    std::ostringstream done;
    try
    {
        std::ifstream in(_inPath);
        if (!in)
            throw std::runtime_error("cannot open " + _inPath);
        std::string line;
        if (!std::getline(in, line))
            throw std::runtime_error("empty file " + _inPath);

        const auto header = SplitCsv(line);
        int ix = -1, iy = -1, ih = -1, iid = -1;
        for (size_t i = 0; i < header.size(); ++i)
        {
            std::string h = header[i];
            std::transform(h.begin(), h.end(), h.begin(), ::tolower);
            if (h == "x") ix = static_cast<int>(i);
            else if (h == "y") iy = static_cast<int>(i);
            else if (h == "rx_h") ih = static_cast<int>(i);
            else if (h == "point_id") iid = static_cast<int>(i);
        }
        if (ix < 0 || iy < 0)
            throw std::runtime_error("header needs x and y columns");

        struct Point
        {
            std::string id, xs, ys;
            double x{0.0}, y{0.0}, h{0.0};
            bool hasH{false};
        };
        std::vector<Point> pts;
        while (std::getline(in, line))
        {
            if (Trim(line).empty()) continue;
            const auto f = SplitCsv(line);
            const int n = static_cast<int>(f.size());
            if (n <= std::max(ix, iy)) continue;
            Point p;
            p.xs = f[ix];
            p.ys = f[iy];
            p.x = std::stod(p.xs);
            p.y = std::stod(p.ys);
            p.id = (iid >= 0 && iid < n) ? f[iid] : std::to_string(pts.size());
            p.hasH = (ih >= 0 && ih < n && !f[ih].empty());
            p.h = p.hasH ? std::stod(f[ih]) : 0.0;
            pts.push_back(p);
        }

        std::vector<GnbConfig> localGnbs;
        std::vector<Obstacle> localObstacles;
        PropagationConfig localConfig;
        {
            std::lock_guard<std::mutex> lock1(gnbMutex);
            std::lock_guard<std::mutex> lock2(obstacleMutex);
            std::lock_guard<std::mutex> lock3(modelMutex);
            localGnbs = gnbConfigs;
            localObstacles = obstacles;
            localConfig = propConfig;
        }
        if (_models.empty())
            _models.push_back(PropagationModelToken(localConfig.model));

        std::ofstream out(_outPath);
        if (!out)
            throw std::runtime_error("cannot write " + _outPath);
        out << "point_id,x,y,rx_h,model,gnb_name,signal_dbm,is_best\n";
        out << std::fixed << std::setprecision(3);

        size_t rows = 0;
        for (const auto &modelName : _models)
        {
            PropagationModel type;
            if (!ParsePropagationModelName(modelName, type))
                throw std::runtime_error("unknown model " + modelName);
            auto model = PropagationModelFactory::Create(type);
            PropagationConfig cfg = localConfig;
            cfg.model = type;
            for (const auto &p : pts)
            {
                if (!running)
                    throw std::runtime_error("plugin shutting down");
                PropagationConfig pcfg = cfg;
                if (p.hasH)
                    pcfg.rxHeightM = p.h;
                math::Vector3d rxPos(p.x, p.y, pcfg.rxHeightM);
                auto result = CalculateSignalAtPoint(rxPos, localGnbs, localObstacles,
                                                     pcfg, model.get());
                for (const auto &[id, signal] : result.allSignals)
                {
                    std::string name = "gNB_" + std::to_string(id);
                    for (const auto &g : localGnbs)
                    {
                        if (g.id == id)
                        {
                            name = g.name;
                            break;
                        }
                    }
                    out << p.id << ',' << p.xs << ',' << p.ys << ',' << pcfg.rxHeightM << ','
                        << modelName << ',' << name << ',' << signal << ','
                        << (id == result.bestGnbId ? 1 : 0) << '\n';
                    ++rows;
                }
            }
        }
        out.close();

        const double secs = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
        done << std::fixed << std::setprecision(2) << "status=ok;out=" << _outPath
             << ";points=" << pts.size() << ";rows=" << rows << ";seconds=" << secs;
        ignmsg << "Batch query: " << pts.size() << " points x " << _models.size()
               << " model(s) -> " << _outPath << " (" << secs << " s)" << std::endl;
    }
    catch (const std::exception &e)
    {
        done.str("");
        done << "status=error;out=" << _outPath << ";reason=" << e.what();
        ignwarn << "Batch query failed: " << e.what() << std::endl;
    }

    msgs::StringMsg msg;
    msg.set_data(done.str());
    queryFileDonePub.Publish(msg);
    batchRunning = false;
}

void HeatmapPlugin::PublishStatus()
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    
    std::lock_guard<std::mutex> lock1(gnbMutex);
    std::lock_guard<std::mutex> lock2(modelMutex);
    
    oss << "model=" << propModel->GetName() << ";"
        << "combine_mode=" << (combineMode == SignalCombineMode::BEST_SERVER ? "best_server" :
                               combineMode == SignalCombineMode::SUM_POWER ? "sum_power" : "sinr") << ";"
        << "gnb_count=" << gnbConfigs.size() << ";"
        << "frequency=" << propConfig.frequencyHz << ";"
        << "rx_height=" << propConfig.rxHeightM << ";"
        << "wall_loss=" << propConfig.defaultMaterial.penetrationLoss_dB << ";"
        << "obstacles=" << obstacles.size() << ";"
        << "shadowing=" << (propConfig.includeShadowing ? "true" : "false") << ";"
        << "strict_reflections=" << (propConfig.strictReflections ? "true" : "false") << ";"
        << "sdf_materials=" << (propConfig.useObstacleMaterials ? "true" : "false") << ";"
        << "batch=" << (batchRunning ? "busy" : "ready");
    
    msgs::StringMsg msg;
    msg.set_data(oss.str());
    statusPub.Publish(msg);
}

// ============================================================================
// PreUpdate / Obstacle Update
// ============================================================================

void HeatmapPlugin::PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm)
{
    if (_info.paused) return;

    uint64_t currentIter = _info.iterations;
    
    static uint64_t lastObstacleUpdate = 0;
    if (currentIter - lastObstacleUpdate >= 50)
    {
        UpdateObstacles(_ecm);
        lastObstacleUpdate = currentIter;
    }

    static uint64_t lastPublish = 0;
    if (currentIter - lastPublish >= 10)
    {
        PublishHeatmap();
        lastPublish = currentIter;
    }
    
    if (currentIter - lastStatusPublish >= 100)
    {
        PublishStatus();
        lastStatusPublish = currentIter;
    }
    
    if (currentIter - lastViewInfoPublish >= 50)
    {
        PublishViewInfo();
        lastViewInfoPublish = currentIter;
    }
}


void HeatmapPlugin::UpdateObstacles(EntityComponentManager &_ecm)
{
    std::vector<Obstacle> newObstacles;

    bool useMaterials;
    double materialFreqHz;
    MaterialProperties defaultMaterial;
    {
        std::lock_guard<std::mutex> lock(modelMutex);
        useMaterials = propConfig.useObstacleMaterials;
        materialFreqHz = propConfig.frequencyHz;
        defaultMaterial = propConfig.defaultMaterial;
    }

    // Visual appearance per (link, pose) - only needed when SDF materials are enabled
    std::unordered_map<std::string, VisualLook> lookByPose;
    std::unordered_map<Entity, VisualLook> firstLookByLink;
    if (useMaterials)
    {
        _ecm.Each<components::Visual, components::ParentEntity, components::Pose>(
            [&](const Entity &visEntity, const components::Visual *,
                const components::ParentEntity *parentComp,
                const components::Pose *visPoseComp) -> bool
            {
                auto matComp = _ecm.Component<components::Material>(visEntity);
                if (!matComp) return true;
                const auto &mat = matComp->Data();
                VisualLook look;
                look.r = mat.Diffuse().R();
                look.g = mat.Diffuse().G();
                look.b = mat.Diffuse().B();
                look.a = mat.Diffuse().A();
                look.specular = (mat.Specular().R() + mat.Specular().G() + mat.Specular().B()) / 3.0;
                auto trComp = _ecm.Component<components::Transparency>(visEntity);
                look.transparency = trComp ? trComp->Data() : 0.0;
                lookByPose[PoseKey(parentComp->Data(), visPoseComp->Data().Pos())] = look;
                firstLookByLink.emplace(parentComp->Data(), look);
                return true;
            });
    }

    _ecm.Each<components::Model, components::Name, components::Pose>(
        [&](const Entity &modelEntity, const components::Model *,
            const components::Name *nameComp, const components::Pose *poseComp) -> bool
        {
            std::string modelName = nameComp->Data();
            std::string lowerName = modelName;
            std::transform(lowerName.begin(), lowerName.end(), lowerName.begin(), ::tolower);
            
            if (lowerName.find("ground") != std::string::npos ||
                lowerName.find("gnb") != std::string::npos ||
                lowerName.find("sun") != std::string::npos)
                return true;

            math::Pose3d modelPose = poseComp->Data();

            _ecm.Each<components::Link, components::ParentEntity, components::Pose>(
                [&](const Entity &linkEntity, const components::Link *,
                    const components::ParentEntity *parentComp,
                    const components::Pose *linkPoseComp) -> bool
                {
                    if (parentComp->Data() != modelEntity) return true;
                    math::Pose3d linkPose = linkPoseComp->Data();

                    _ecm.Each<components::Collision, components::ParentEntity, 
                             components::Geometry, components::Pose>(
                        [&](const Entity &, const components::Collision *,
                            const components::ParentEntity *collParentComp,
                            const components::Geometry *geomComp,
                            const components::Pose *collPoseComp) -> bool
                        {
                            if (collParentComp->Data() != linkEntity) return true;

                            const sdf::Geometry &geom = geomComp->Data();
                            math::Pose3d collPose = collPoseComp->Data();
                            math::Pose3d worldPose = modelPose * linkPose * collPose;

                            Obstacle obs;
                            obs.name = modelName;
                            obs.position = worldPose.Pos();
                            obs.material = defaultMaterial;

                            if (useMaterials)
                            {
                                // visual with the same pose as this collision, else the
                                // link's first visual
                                const VisualLook *look = nullptr;
                                auto it = lookByPose.find(PoseKey(linkEntity, collPose.Pos()));
                                if (it != lookByPose.end())
                                    look = &it->second;
                                else
                                {
                                    auto it2 = firstLookByLink.find(linkEntity);
                                    if (it2 != firstLookByLink.end())
                                        look = &it2->second;
                                }
                                if (look)
                                {
                                    const double opacity = look->a * (1.0 - look->transparency);
                                    obs.material = MaterialFromAppearance(look->r, look->g, look->b,
                                        opacity, look->specular, materialFreqHz, materialMapping);
                                }
                            }

                            bool valid = false;
                            if (geom.Type() == sdf::GeometryType::BOX && geom.BoxShape())
                            {
                                obs.size = geom.BoxShape()->Size();
                                valid = true;
                            }
                            else if (geom.Type() == sdf::GeometryType::CYLINDER && geom.CylinderShape())
                            {
                                double r = geom.CylinderShape()->Radius();
                                double h = geom.CylinderShape()->Length();
                                obs.size = math::Vector3d(r * 2, r * 2, h);
                                valid = true;
                            }

                            if (valid)
                            {
                                math::Vector3d halfSize = obs.size / 2.0;
                                obs.bbox = math::AxisAlignedBox(
                                    obs.position - halfSize, obs.position + halfSize);
                                newObstacles.push_back(obs);
                            }
                            return true;
                        });
                    return true;
                });
            return true;
        });

    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(obstacleMutex);
        if (materialsDirty.exchange(false))
            changed = true;
        else if (newObstacles.size() != obstacles.size())
            changed = true;
        else
        {
            for (size_t i = 0; i < newObstacles.size(); ++i)
            {
                if (newObstacles[i].position.Distance(obstacles[i].position) > 0.01)
                {
                    changed = true;
                    break;
                }
            }
        }
        
        if (changed)
        {
            obstacles = std::move(newObstacles);
            needsRecalculation = true;
        }
    }
}

// ============================================================================
// Worker Loop / Heatmap Generation
// ============================================================================

void HeatmapPlugin::WorkerLoop()
{
    while (running)
    {
        if (!needsRecalculation)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        
        needsRecalculation = false;

        ViewState localView;
        {
            std::lock_guard<std::mutex> lock(viewMutex);
            localView = viewState;
        }

        double minX = localView.GetMinX();
        double minY = localView.GetMinY();
        double visibleWidth = localView.GetVisibleWidth();
        double visibleHeight = localView.GetVisibleHeight();

        std::vector<float> newPixels(gridW * gridH);
        std::vector<int> newBestServer(gridW * gridH);

        std::vector<GnbConfig> localGnbs;
        std::vector<Obstacle> localObstacles;
        PropagationConfig localConfig;
        std::unique_ptr<IPropagationModel> localModel;
        SignalCombineMode localCombineMode;
        
        {
            std::lock_guard<std::mutex> lock1(gnbMutex);
            std::lock_guard<std::mutex> lock2(obstacleMutex);
            std::lock_guard<std::mutex> lock3(modelMutex);
            localGnbs = gnbConfigs;
            localObstacles = obstacles;
            localConfig = propConfig;
            localModel = PropagationModelFactory::Create(localConfig.model);
            localCombineMode = combineMode;
        }

        for (int y = 0; y < gridH && running; ++y)
        {
            for (int x = 0; x < gridW; ++x)
            {
                double nx = static_cast<double>(x) / (gridW - 1);
                double ny = static_cast<double>(y) / (gridH - 1);
                
                double worldX = minX + nx * visibleWidth;
                double worldY = minY + ny * visibleHeight;

                math::Vector3d rxPos(worldX, worldY, localConfig.rxHeightM);

                auto result = CalculateSignalAtPoint(rxPos, localGnbs, localObstacles,
                                                     localConfig, localModel.get());

                float displayValue;
                switch (localCombineMode)
                {
                    case SignalCombineMode::BEST_SERVER:
                        displayValue = static_cast<float>(result.bestSignalDbm);
                        break;
                    case SignalCombineMode::SUM_POWER:
                        displayValue = static_cast<float>(result.totalPowerDbm);
                        break;
                    case SignalCombineMode::INTERFERENCE:
                        displayValue = static_cast<float>(result.sinrDb);
                        break;
                }

                newPixels[y * gridW + x] = displayValue;
                newBestServer[y * gridW + x] = result.bestGnbId;
            }
        }

        {
            std::lock_guard<std::mutex> lock(bufMutex);
            pixels = std::move(newPixels);
            bestServerMap = std::move(newBestServer);
        }

        igndbg << "Heatmap recalculated with " << localGnbs.size() << " gNBs" << std::endl;
    }
}

void HeatmapPlugin::PublishHeatmap()
{
    msgs::Image msg;
    msg.set_width(gridW);
    msg.set_height(gridH);
    msg.set_pixel_format_type(msgs::PixelFormatType::RGB_INT8);
    msg.set_step(gridW * 3);

    std::vector<uint8_t> rgbData(gridW * gridH * 3);

    // Color ranges depend on combine mode
    float minVal, maxVal;
    {
        std::lock_guard<std::mutex> lock(modelMutex);
        if (combineMode == SignalCombineMode::INTERFERENCE)
        {
            minVal = -10.0f;  // SINR range
            maxVal = 30.0f;
        }
        else
        {
            minVal = -120.0f;  // dBm range
            maxVal = -30.0f;
        }
    }
    
    const float range = maxVal - minVal;

    {
        std::lock_guard<std::mutex> lock(bufMutex);
        
        for (int i = 0; i < gridW * gridH; ++i)
        {
            float val = pixels[i];
            
            if (val <= minVal)
            {
                rgbData[i * 3 + 0] = 30;
                rgbData[i * 3 + 1] = 30;
                rgbData[i * 3 + 2] = 50;
                continue;
            }
            
            float normalized = (val - minVal) / range;
            normalized = std::clamp(normalized, 0.0f, 1.0f);

            uint8_t r, g, b;
            
            if (normalized < 0.25f)
            {
                float t = normalized / 0.25f;
                r = 0; g = static_cast<uint8_t>(255 * t); b = 255;
            }
            else if (normalized < 0.5f)
            {
                float t = (normalized - 0.25f) / 0.25f;
                r = 0; g = 255; b = static_cast<uint8_t>(255 * (1 - t));
            }
            else if (normalized < 0.75f)
            {
                float t = (normalized - 0.5f) / 0.25f;
                r = static_cast<uint8_t>(255 * t); g = 255; b = 0;
            }
            else
            {
                float t = (normalized - 0.75f) / 0.25f;
                r = 255; g = static_cast<uint8_t>(255 * (1 - t)); b = 0;
            }

            rgbData[i * 3 + 0] = r;
            rgbData[i * 3 + 1] = g;
            rgbData[i * 3 + 2] = b;
        }
    }

    msg.set_data(rgbData.data(), rgbData.size());
    heatmapPub.Publish(msg);
}

IGNITION_ADD_PLUGIN(
    heatmap_plugin::HeatmapPlugin,
    System,
    HeatmapPlugin::ISystemConfigure,
    HeatmapPlugin::ISystemPreUpdate)

IGNITION_ADD_PLUGIN_ALIAS(
    heatmap_plugin::HeatmapPlugin,
    "heatmap_plugin::HeatmapPlugin")