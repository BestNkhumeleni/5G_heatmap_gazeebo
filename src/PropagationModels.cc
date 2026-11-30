#include "heatmap_plugin/PropagationModels.hh"
#include <algorithm>
#include <cmath>
#include <limits>

namespace heatmap_plugin
{

// Speed of light
constexpr double C = 299792458.0;
constexpr double kPi = 3.14159265358979323846;

// ============================================================================
// Utility Functions
// ============================================================================

bool RayIntersectsAABB(
    const ignition::math::Vector3d& origin,
    const ignition::math::Vector3d& dir,
    double maxDist,
    const ignition::math::AxisAlignedBox& box,
    double& tMin,
    double& tMax)
{
    tMin = 0.0;
    tMax = maxDist;

    for (int i = 0; i < 3; ++i)
    {
        double o = (i == 0) ? origin.X() : (i == 1) ? origin.Y() : origin.Z();
        double d = (i == 0) ? dir.X() : (i == 1) ? dir.Y() : dir.Z();
        double bmin = (i == 0) ? box.Min().X() : (i == 1) ? box.Min().Y() : box.Min().Z();
        double bmax = (i == 0) ? box.Max().X() : (i == 1) ? box.Max().Y() : box.Max().Z();

        if (std::abs(d) < 1e-8)
        {
            if (o < bmin || o > bmax) return false;
        }
        else
        {
            double invD = 1.0 / d;
            double t1 = (bmin - o) * invD;
            double t2 = (bmax - o) * invD;
            if (t1 > t2) std::swap(t1, t2);
            tMin = std::max(tMin, t1);
            tMax = std::min(tMax, t2);
            if (tMin > tMax) return false;
        }
    }
    return tMax > 0 && tMin < maxDist;
}

ignition::math::Vector3d GetBoxNormal(
    const ignition::math::Vector3d& hitPoint,
    const ignition::math::AxisAlignedBox& box)
{
    const double eps = 0.001;
    if (std::abs(hitPoint.X() - box.Min().X()) < eps) return {-1, 0, 0};
    if (std::abs(hitPoint.X() - box.Max().X()) < eps) return {1, 0, 0};
    if (std::abs(hitPoint.Y() - box.Min().Y()) < eps) return {0, -1, 0};
    if (std::abs(hitPoint.Y() - box.Max().Y()) < eps) return {0, 1, 0};
    if (std::abs(hitPoint.Z() - box.Min().Z()) < eps) return {0, 0, -1};
    if (std::abs(hitPoint.Z() - box.Max().Z()) < eps) return {0, 0, 1};
    return {0, 0, 1};
}

// ============================================================================
// IPropagationModel Base Class
// ============================================================================

bool IPropagationModel::IsLineOfSight(
    const ignition::math::Vector3d& from,
    const ignition::math::Vector3d& to,
    const std::vector<Obstacle>& obstacles)
{
    auto dir = to - from;
    double length = dir.Length();
    if (length < 0.01) return true;
    dir /= length;

    for (const auto& obs : obstacles)
    {
        double tMin, tMax;
        if (RayIntersectsAABB(from, dir, length, obs.bbox, tMin, tMax))
        {
            if (tMin > 0.01 && tMin < length - 0.01)
                return false;
        }
    }
    return true;
}

int IPropagationModel::CountWallPenetrations(
    const ignition::math::Vector3d& from,
    const ignition::math::Vector3d& to,
    const std::vector<Obstacle>& obstacles)
{
    auto dir = to - from;
    double length = dir.Length();
    if (length < 0.01) return 0;
    dir /= length;

    int count = 0;
    for (const auto& obs : obstacles)
    {
        double tMin, tMax;
        if (RayIntersectsAABB(from, dir, length, obs.bbox, tMin, tMax))
        {
            if (tMin > 0.01 && tMin < length - 0.01)
                ++count;
        }
    }
    return count;
}

double IPropagationModel::PenetrationLossDb(
    const ignition::math::Vector3d& from,
    const ignition::math::Vector3d& to,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config)
{
    // Original behaviour: identical arithmetic (count x default loss)
    if (!config.useObstacleMaterials)
        return CountWallPenetrations(from, to, obstacles) *
               config.defaultMaterial.penetrationLoss_dB;

    auto dir = to - from;
    double length = dir.Length();
    if (length < 0.01) return 0.0;
    dir /= length;

    double loss = 0.0;
    for (const auto& obs : obstacles)
    {
        double tMin, tMax;
        if (RayIntersectsAABB(from, dir, length, obs.bbox, tMin, tMax))
        {
            if (tMin > 0.01 && tMin < length - 0.01)
                loss += obs.material.penetrationLoss_dB;
        }
    }
    return loss;
}

// ============================================================================
// Antenna pattern and SDF appearance -> material mapping
// ============================================================================

double AntennaPatternGainDb(const AntennaPattern& pattern,
                            const ignition::math::Vector3d& txPos,
                            const ignition::math::Vector3d& rxPos)
{
    if (!pattern.enabled) return 0.0;
    const double dx = rxPos.X() - txPos.X();
    const double dy = rxPos.Y() - txPos.Y();
    const double dz = rxPos.Z() - txPos.Z();
    const double rad2deg = 180.0 / kPi;

    // Horizontal: A_H = -min(12 (phi / phi_3dB)^2, A_m)
    double phi = std::atan2(dy, dx) * rad2deg - pattern.boresightDeg;
    phi = std::fmod(phi + 180.0, 360.0);
    if (phi < 0.0) phi += 360.0;
    phi -= 180.0;
    const double hpbw = std::max(pattern.hpbwDeg, 1e-3);
    double aH = -std::min(12.0 * (phi / hpbw) * (phi / hpbw), pattern.maxAttenDb);
    if (pattern.vbwDeg <= 0.0) return aH;

    // Vertical: A_V = -min(12 ((e - tilt) / theta_3dB)^2, SLA_V), e = depression angle
    const double d2 = std::sqrt(dx * dx + dy * dy);
    const double e = std::atan2(-dz, d2) * rad2deg;
    const double t = (e - pattern.downtiltDeg) / pattern.vbwDeg;
    const double aV = -std::min(12.0 * t * t, pattern.slaVDb);
    return -std::min(-(aH + aV), pattern.maxAttenDb);
}

MaterialProperties MaterialFromAppearance(double r, double g, double b, double opacity,
                                          double specular, double frequencyHz,
                                          const MaterialMapping& mapping)
{
    const double f = frequencyHz / 1e9;
    const double maxc = std::max({r, g, b});
    const double minc = std::min({r, g, b});

    MaterialProperties m;
    double base;
    if (g - std::max(r, b) > 0.08 && opacity < 0.999)
    {
        // thesis 3.4.1: semi-transparent models represent vegetation / penetrable objects
        m.name = "vegetation";
        base = mapping.vegetationDb;
    }
    else if (b - std::max(r, g) > 0.08)
    {
        m.name = "glass";
        base = mapping.glassDb >= 0.0 ? mapping.glassDb : 2.0 + 0.2 * f;
    }
    else if (maxc - minc < 0.12)
    {
        if (specular >= 0.8)
        {
            m.name = "metal";
            base = mapping.metalDb;
        }
        else
        {
            m.name = "concrete";
            base = mapping.concreteDb >= 0.0 ? mapping.concreteDb : 5.0 + 4.0 * f;
        }
    }
    else if (r - g > 0.15 && r - b > 0.15)
    {
        m.name = "brick";  // no TR 38.901 entry: concrete formula
        base = mapping.concreteDb >= 0.0 ? mapping.concreteDb : 5.0 + 4.0 * f;
    }
    else if (r >= g && g >= b)
    {
        m.name = "wood";
        base = mapping.woodDb >= 0.0 ? mapping.woodDb : 4.85 + 0.12 * f;
    }
    else
    {
        m.name = "concrete";
        base = mapping.concreteDb >= 0.0 ? mapping.concreteDb : 5.0 + 4.0 * f;
    }

    const double a = std::clamp(opacity, 0.0, 1.0);
    m.penetrationLoss_dB = (a >= 0.999) ? base : base * a;
    m.reflectionCoeff = std::clamp(specular, 0.05, 0.99);
    m.absorptionCoeff = 1.0 - m.reflectionCoeff;
    return m;
}

// ============================================================================
// Free Space Model
// ============================================================================

double FreeSpaceModel::FSPL_dB(double distanceM, double frequencyHz)
{
    if (distanceM < 0.1) distanceM = 0.1;
    // FSPL = 20*log10(d) + 20*log10(f) + 20*log10(4*pi/c)
    // Simplified: 20*log10(d) + 20*log10(f) - 147.55
    return 20.0 * std::log10(distanceM) + 20.0 * std::log10(frequencyHz) - 147.55;
}

double FreeSpaceModel::CalculateReceivedPower(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config)
{
    double distance = txPos.Distance(rxPos);
    double pathLoss = FSPL_dB(distance, config.frequencyHz);
    
    // FSPL doesn't have NLOS variant, so we add wall penetration loss
    pathLoss += PenetrationLossDb(txPos, rxPos, obstacles, config);
    
    // Check if inside obstacle
    for (const auto& obs : obstacles)
    {
        if (obs.bbox.Contains(rxPos))
            return -150.0;  // No signal inside
    }
    
    double rxPower = config.txPowerDbm + config.txAntennaGainDbi + 
                     config.rxAntennaGainDbi - pathLoss;
    
    return std::clamp(rxPower, -150.0, config.txPowerDbm);
}

// ============================================================================
// 3GPP UMi Model (TR 38.901)
// ============================================================================

double ThreeGPPUMiModel::CalculateBreakpointDistance(
    double frequencyHz,
    double hBS_m,
    double hUT_m) const
{
    // Effective antenna heights for UMi Street Canyon
    double hE = 1.0;  // Effective environment height
    double hBS_eff = hBS_m - hE;
    double hUT_eff = hUT_m - hE;
    
    // Breakpoint distance
    return 4.0 * hBS_eff * hUT_eff * frequencyHz / C;
}

double ThreeGPPUMiModel::CalculateLosPathLoss(
    double distance3D_m,
    double distance2D_m,
    double frequencyHz,
    double hBS_m,
    double hUT_m) const
{
    double fc_GHz = frequencyHz / 1e9;
    double dBP = CalculateBreakpointDistance(frequencyHz, hBS_m, hUT_m);
    
    double PL;
    if (distance2D_m <= dBP)
    {
        // PL1 for d2D <= d'BP
        PL = 32.4 + 21.0 * std::log10(distance3D_m) + 20.0 * std::log10(fc_GHz);
    }
    else
    {
        // PL2 for d2D > d'BP
        PL = 32.4 + 40.0 * std::log10(distance3D_m) + 20.0 * std::log10(fc_GHz)
             - 9.5 * std::log10(dBP * dBP + (hBS_m - hUT_m) * (hBS_m - hUT_m));
    }
    
    return PL;
}

double ThreeGPPUMiModel::CalculateNlosPathLoss(
    double distance3D_m,
    double distance2D_m,
    double frequencyHz,
    double hBS_m,
    double hUT_m) const
{
    double fc_GHz = frequencyHz / 1e9;
    
    // =========================================================================
    // 3GPP TR 38.901 UMi Street Canyon NLOS Path Loss (Table 7.4.1-1)
    // =========================================================================
    // PL_UMi-NLOS = 35.3*log10(d3D) + 22.4 + 21.3*log10(fc) - 0.3*(hUT - 1.5)
    // Valid range: 10m <= d2D <= 5000m
    // =========================================================================
    
    double PL_NLOS = 35.3 * std::log10(distance3D_m) 
                    + 22.4
                    + 21.3 * std::log10(fc_GHz)
                    - 0.3 * (hUT_m - 1.5);
    
    // LOS path loss (for max comparison per 3GPP spec)
    double PL_LOS = CalculateLosPathLoss(distance3D_m, distance2D_m, 
                                         frequencyHz, hBS_m, hUT_m);
    
    // NLOS path loss is max of NLOS formula and LOS path loss
    return std::max(PL_NLOS, PL_LOS);
}

double ThreeGPPUMiModel::CalculateLosProbability(double distance2D_m) const
{
    // LOS probability for UMi Street Canyon
    if (distance2D_m <= 18.0)
        return 1.0;
    else
        return (18.0 / distance2D_m) + std::exp(-distance2D_m / 36.0) * (1.0 - 18.0 / distance2D_m);
}

double ThreeGPPUMiModel::CalculateReceivedPower(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config)
{
    // Check if inside obstacle
    for (const auto& obs : obstacles)
    {
        if (obs.bbox.Contains(rxPos))
            return -150.0;
    }
    
    double dx = rxPos.X() - txPos.X();
    double dy = rxPos.Y() - txPos.Y();
    double dz = rxPos.Z() - txPos.Z();
    
    double distance2D = std::sqrt(dx * dx + dy * dy);
    double distance3D = std::sqrt(dx * dx + dy * dy + dz * dz);
    
    if (distance3D < 1.0) distance3D = 1.0;
    if (distance2D < 1.0) distance2D = 1.0;
    
    // Determine LOS/NLOS based on actual geometry
    bool isLOS = IsLineOfSight(txPos, rxPos, obstacles);
    
    double pathLoss;
    double shadowingStd;
    
    if (isLOS)
    {
        pathLoss = CalculateLosPathLoss(distance3D, distance2D, 
                                        config.frequencyHz,
                                        config.txHeightM, config.rxHeightM);
        shadowingStd = config.shadowingStdLos_dB;
    }
    else
    {
        // =====================================================================
        // IMPORTANT: 3GPP NLOS path loss is a STATISTICAL model that already
        // accounts for obstruction effects. Do NOT add additional wall
        // penetration loss - that would double-count the obstruction.
        // =====================================================================
        pathLoss = CalculateNlosPathLoss(distance3D, distance2D,
                                         config.frequencyHz,
                                         config.txHeightM, config.rxHeightM);
        shadowingStd = config.shadowingStdNlos_dB;
        
        // NO additional wall penetration loss for 3GPP models!
        // The NLOS formula already accounts for obstruction statistically.
    }
    
    // Add shadowing (log-normal)
    double shadowing = 0.0;
    if (config.includeShadowing)
    {
        std::normal_distribution<double> dist(0.0, shadowingStd);
        shadowing = dist(rng_);
    }
    
    double rxPower = config.txPowerDbm + config.txAntennaGainDbi +
                     config.rxAntennaGainDbi - pathLoss + shadowing;
    
    return std::clamp(rxPower, -150.0, config.txPowerDbm);
}

// ============================================================================
// 3GPP UMa Model (TR 38.901)
// ============================================================================

double ThreeGPPUMaModel::CalculateLosPathLoss(
    double distance3D_m,
    double distance2D_m,
    double frequencyHz,
    double hBS_m,
    double hUT_m) const
{
    double fc_GHz = frequencyHz / 1e9;
    
    // Breakpoint distance for UMa
    double hE = 1.0;
    double hBS_eff = hBS_m - hE;
    double hUT_eff = hUT_m - hE;
    double dBP = 4.0 * hBS_eff * hUT_eff * frequencyHz / C;
    
    double PL;
    if (distance2D_m <= dBP)
    {
        PL = 28.0 + 22.0 * std::log10(distance3D_m) + 20.0 * std::log10(fc_GHz);
    }
    else
    {
        PL = 28.0 + 40.0 * std::log10(distance3D_m) + 20.0 * std::log10(fc_GHz)
             - 9.0 * std::log10(dBP * dBP + (hBS_m - hUT_m) * (hBS_m - hUT_m));
    }
    
    return PL;
}

double ThreeGPPUMaModel::CalculateNlosPathLoss(
    double distance3D_m,
    double distance2D_m,
    double frequencyHz,
    double hBS_m,
    double hUT_m) const
{
    double fc_GHz = frequencyHz / 1e9;
    
    // =========================================================================
    // 3GPP TR 38.901 UMa NLOS Path Loss (Table 7.4.1-1)
    // =========================================================================
    // PL_UMa-NLOS = 13.54 + 39.08*log10(d3D) + 20*log10(fc) - 0.6*(hUT - 1.5)
    // Valid range: 10m <= d2D <= 5000m
    // =========================================================================
    
    double PL_NLOS = 13.54 
                    + 39.08 * std::log10(distance3D_m)
                    + 20.0 * std::log10(fc_GHz)
                    - 0.6 * (hUT_m - 1.5);
    
    double PL_LOS = CalculateLosPathLoss(distance3D_m, distance2D_m,
                                         frequencyHz, hBS_m, hUT_m);
    
    return std::max(PL_NLOS, PL_LOS);
}

double ThreeGPPUMaModel::CalculateLosProbability(double distance2D_m, double hUT_m) const
{
    if (distance2D_m <= 18.0)
        return 1.0;
    
    double C_val = 0.0;
    if (hUT_m > 13.0)
    {
        C_val = std::pow((hUT_m - 13.0) / 10.0, 1.5);
    }
    
    return (18.0 / distance2D_m + std::exp(-distance2D_m / 63.0) * (1.0 - 18.0 / distance2D_m))
           * (1.0 + C_val * 5.0 / 4.0 * std::pow(distance2D_m / 100.0, 3.0) 
              * std::exp(-distance2D_m / 150.0));
}

double ThreeGPPUMaModel::CalculateReceivedPower(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config)
{
    for (const auto& obs : obstacles)
    {
        if (obs.bbox.Contains(rxPos))
            return -150.0;
    }
    
    double dx = rxPos.X() - txPos.X();
    double dy = rxPos.Y() - txPos.Y();
    double dz = rxPos.Z() - txPos.Z();
    
    double distance2D = std::sqrt(dx * dx + dy * dy);
    double distance3D = std::sqrt(dx * dx + dy * dy + dz * dz);
    
    if (distance3D < 1.0) distance3D = 1.0;
    if (distance2D < 1.0) distance2D = 1.0;
    
    bool isLOS = IsLineOfSight(txPos, rxPos, obstacles);
    
    double pathLoss;
    double shadowingStd;
    
    if (isLOS)
    {
        pathLoss = CalculateLosPathLoss(distance3D, distance2D,
                                        config.frequencyHz,
                                        config.txHeightM, config.rxHeightM);
        shadowingStd = 4.0;  // UMa LOS
    }
    else
    {
        // =====================================================================
        // IMPORTANT: 3GPP NLOS path loss is a STATISTICAL model that already
        // accounts for obstruction effects. Do NOT add additional wall
        // penetration loss - that would double-count the obstruction.
        // =====================================================================
        pathLoss = CalculateNlosPathLoss(distance3D, distance2D,
                                         config.frequencyHz,
                                         config.txHeightM, config.rxHeightM);
        shadowingStd = 6.0;  // UMa NLOS
        
        // NO additional wall penetration loss for 3GPP models!
        // The NLOS formula already accounts for obstruction statistically.
    }
    
    double shadowing = 0.0;
    if (config.includeShadowing)
    {
        std::normal_distribution<double> dist(0.0, shadowingStd);
        shadowing = dist(rng_);
    }
    
    double rxPower = config.txPowerDbm + config.txAntennaGainDbi +
                     config.rxAntennaGainDbi - pathLoss + shadowing;
    
    return std::clamp(rxPower, -150.0, config.txPowerDbm);
}

// ============================================================================
// Ray Tracing Model
// ============================================================================

RayHit RayTracingModel::TraceRay(
    const ignition::math::Vector3d& origin,
    const ignition::math::Vector3d& direction,
    double maxDistance,
    const std::vector<Obstacle>& obstacles) const
{
    RayHit closest;
    closest.distance = maxDistance;
    
    for (const auto& obs : obstacles)
    {
        double tMin, tMax;
        if (RayIntersectsAABB(origin, direction, maxDistance, obs.bbox, tMin, tMax))
        {
            if (tMin > 0.001 && tMin < closest.distance)
            {
                closest.hit = true;
                closest.distance = tMin;
                closest.point = origin + direction * tMin;
                closest.normal = GetBoxNormal(closest.point, obs.bbox);
                closest.obstacle = &obs;
            }
        }
    }
    
    return closest;
}

ignition::math::Vector3d RayTracingModel::ReflectDirection(
    const ignition::math::Vector3d& incident,
    const ignition::math::Vector3d& normal) const
{
    return incident - normal * 2.0 * incident.Dot(normal);
}

ignition::math::Vector3d RayTracingModel::CalculateReflectionPoint(
    const ignition::math::Vector3d& source,
    const ignition::math::Vector3d& target,
    const ignition::math::Vector3d& planePoint,
    const ignition::math::Vector3d& planeNormal) const
{
    // Mirror the source across the plane
    double d = (source - planePoint).Dot(planeNormal);
    auto mirroredSource = source - planeNormal * 2.0 * d;
    
    // Find intersection of line from mirrored source to target with plane
    auto dir = target - mirroredSource;
    double denom = dir.Dot(planeNormal);
    
    if (std::abs(denom) < 1e-8)
        return planePoint;  // Parallel to plane
    
    double t = (planePoint - mirroredSource).Dot(planeNormal) / denom;
    return mirroredSource + dir * t;
}

double RayTracingModel::CalculateDiffractionLoss(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const ignition::math::Vector3d& edgePos,
    double frequencyHz) const
{
    // Knife-edge diffraction using Fresnel parameter
    double d1 = txPos.Distance(edgePos);
    double d2 = edgePos.Distance(rxPos);
    double dTotal = txPos.Distance(rxPos);
    
    // Height of obstruction above LOS
    auto losDir = (rxPos - txPos).Normalized();
    double tEdge = (edgePos - txPos).Dot(losDir);
    auto losPoint = txPos + losDir * tEdge;
    double h = (edgePos - losPoint).Length();
    
    // Fresnel parameter
    double lambda = C / frequencyHz;
    double v = h * std::sqrt(2.0 / lambda * (1.0 / d1 + 1.0 / d2));
    
    // Approximate diffraction loss (dB)
    double loss;
    if (v < -0.78)
        loss = 0.0;
    else if (v < 0)
        loss = 6.02 + 9.11 * v - 1.27 * v * v;
    else if (v < 2.4)
        loss = 6.02 + 9.0 * v + 1.65 * v * v;
    else
        loss = 13.0 + 20.0 * std::log10(v);
    
    return std::max(0.0, loss);
}

std::vector<RayPath> RayTracingModel::FindPaths(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config) const
{
    std::vector<RayPath> paths;
    double directDist = txPos.Distance(rxPos);
    
    // 1. Direct path (LOS or through obstacles)
    {
        RayPath direct;
        direct.type = RayPath::Type::LOS;
        direct.totalDistance = directDist;
        direct.waypoints = {txPos, rxPos};
        direct.pathLoss_dB = FreeSpaceModel::FSPL_dB(directDist, config.frequencyHz);
        
        // Check for obstructions
        auto dir = (rxPos - txPos).Normalized();
        auto hit = TraceRay(txPos, dir, directDist, obstacles);
        
        if (hit.hit && hit.distance < directDist - 0.1)
        {
            // Ray tracing uses explicit wall penetration loss
            direct.pathLoss_dB += IPropagationModel::PenetrationLossDb(txPos, rxPos, obstacles, config);
        }
        
        paths.push_back(direct);
    }
    
    // 2. Single-bounce reflections
    if (config.maxReflections >= 1)
    {
        for (const auto& obs : obstacles)
        {
            // Try each face of the box as a potential reflector
            std::vector<std::pair<ignition::math::Vector3d, ignition::math::Vector3d>> faces = {
                {obs.position + ignition::math::Vector3d(obs.size.X()/2, 0, 0), {1, 0, 0}},
                {obs.position - ignition::math::Vector3d(obs.size.X()/2, 0, 0), {-1, 0, 0}},
                {obs.position + ignition::math::Vector3d(0, obs.size.Y()/2, 0), {0, 1, 0}},
                {obs.position - ignition::math::Vector3d(0, obs.size.Y()/2, 0), {0, -1, 0}},
            };
            
            for (const auto& [planePoint, planeNormal] : faces)
            {
                // Strict mode: tx and rx must both be in front of this face
                if (config.strictReflections &&
                    ((txPos - planePoint).Dot(planeNormal) <= 0.0 ||
                     (rxPos - planePoint).Dot(planeNormal) <= 0.0))
                    continue;

                auto reflPoint = CalculateReflectionPoint(txPos, rxPos, planePoint, planeNormal);
                
                // Check if reflection point is on the building face
                bool onFace = true;
                double margin = 0.1;
                if (std::abs(planeNormal.X()) > 0.5)
                {
                    onFace = reflPoint.Y() >= obs.bbox.Min().Y() - margin &&
                             reflPoint.Y() <= obs.bbox.Max().Y() + margin &&
                             reflPoint.Z() >= obs.bbox.Min().Z() - margin &&
                             reflPoint.Z() <= obs.bbox.Max().Z() + margin;
                }
                else if (std::abs(planeNormal.Y()) > 0.5)
                {
                    onFace = reflPoint.X() >= obs.bbox.Min().X() - margin &&
                             reflPoint.X() <= obs.bbox.Max().X() + margin &&
                             reflPoint.Z() >= obs.bbox.Min().Z() - margin &&
                             reflPoint.Z() <= obs.bbox.Max().Z() + margin;
                }
                
                if (!onFace) continue;
                
                // Check if both segments are unobstructed (or at least reach the surface)
                double d1 = txPos.Distance(reflPoint);
                double d2 = reflPoint.Distance(rxPos);
                
                if (d1 < 0.5 || d2 < 0.5) continue;

                // Strict mode: both legs must be unobstructed
                if (config.strictReflections &&
                    (!IPropagationModel::IsLineOfSight(txPos, reflPoint, obstacles) ||
                     !IPropagationModel::IsLineOfSight(reflPoint, rxPos, obstacles)))
                    continue;
                
                RayPath reflected;
                reflected.type = RayPath::Type::REFLECTED;
                reflected.totalDistance = d1 + d2;
                reflected.numReflections = 1;
                reflected.waypoints = {txPos, reflPoint, rxPos};
                
                // Path loss = FSPL for total distance + reflection loss
                reflected.pathLoss_dB = FreeSpaceModel::FSPL_dB(reflected.totalDistance, config.frequencyHz);
                const double gamma = config.useObstacleMaterials ? obs.material.reflectionCoeff
                                                                 : config.defaultMaterial.reflectionCoeff;
                reflected.pathLoss_dB += 10.0 * std::log10(1.0 / (gamma * gamma));
                
                // Only add if path loss is reasonable
                if (reflected.pathLoss_dB < 200.0)
                    paths.push_back(reflected);
            }
        }
    }
    
    return paths;
}

double RayTracingModel::CombinePaths(
    const std::vector<RayPath>& paths,
    double frequencyHz) const
{
    if (paths.empty()) return -150.0;
    
    // Convert path losses to linear power and sum (incoherent addition)
    double totalPowerLinear = 0.0;
    
    for (const auto& path : paths)
    {
        double powerLinear = std::pow(10.0, -path.pathLoss_dB / 10.0);
        totalPowerLinear += powerLinear;
    }
    
    // Convert back to dB
    if (totalPowerLinear > 0)
        return -10.0 * std::log10(totalPowerLinear);
    else
        return 200.0;  // Very high loss
}

double RayTracingModel::CalculateReceivedPower(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config)
{
    // Check if inside obstacle
    for (const auto& obs : obstacles)
    {
        if (obs.bbox.Contains(rxPos))
            return -150.0;
    }
    
    // Find all paths
    auto paths = FindPaths(txPos, rxPos, obstacles, config);
    
    // Combine paths
    double combinedPathLoss = CombinePaths(paths, config.frequencyHz);
    
    double rxPower = config.txPowerDbm + config.txAntennaGainDbi +
                     config.rxAntennaGainDbi - combinedPathLoss;
    
    return std::clamp(rxPower, -150.0, config.txPowerDbm);
}

// ============================================================================
// Hybrid Model
// ============================================================================

// ============================================================================
// 3GPP RMa Model (TR 38.901 Table 7.4.1-1)
// ============================================================================

double ThreeGPPRMaModel::LosPathLoss(double d3, double d2, double frequencyHz,
                                     double hBS, double hUT, double h)
{
    const double fc = frequencyHz / 1e9;
    const double dBP = 2.0 * kPi * hBS * hUT * frequencyHz / C;
    const double a1 = std::min(0.03 * std::pow(h, 1.72), 10.0);
    const double a2 = std::min(0.044 * std::pow(h, 1.72), 14.77);
    auto pl1 = [&](double d) {
        return 20.0 * std::log10(40.0 * kPi * d * fc / 3.0) + a1 * std::log10(d) - a2 +
               0.002 * std::log10(h) * d;
    };
    if (d2 <= dBP)
        return pl1(d3);
    return pl1(dBP) + 40.0 * std::log10(d3 / dBP);
}

double ThreeGPPRMaModel::NlosPathLoss(double d3, double d2, double frequencyHz,
                                      double hBS, double hUT, double h, double W)
{
    const double fc = frequencyHz / 1e9;
    const double plNlos = 161.04 - 7.1 * std::log10(W) + 7.5 * std::log10(h) -
        (24.37 - 3.7 * (h / hBS) * (h / hBS)) * std::log10(hBS) +
        (43.42 - 3.1 * std::log10(hBS)) * (std::log10(d3) - 3.0) +
        20.0 * std::log10(fc) -
        (3.2 * std::pow(std::log10(11.75 * hUT), 2.0) - 4.97);
    return std::max(LosPathLoss(d3, d2, frequencyHz, hBS, hUT, h), plNlos);
}

double ThreeGPPRMaModel::CalculateReceivedPower(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config)
{
    for (const auto& obs : obstacles)
    {
        if (obs.bbox.Contains(rxPos))
            return -150.0;
    }

    double dx = rxPos.X() - txPos.X();
    double dy = rxPos.Y() - txPos.Y();
    double dz = rxPos.Z() - txPos.Z();
    double distance2D = std::sqrt(dx * dx + dy * dy);
    double distance3D = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (distance3D < 1.0) distance3D = 1.0;
    if (distance2D < 1.0) distance2D = 1.0;

    const double hBS = std::max(config.txHeightM, 1.0);
    const double hUT = std::max(config.rxHeightM, 0.1);
    const double h = std::max(config.rmaAvgBuildingHeightM, 0.1);
    const double W = std::max(config.rmaStreetWidthM, 0.1);

    bool isLOS = IsLineOfSight(txPos, rxPos, obstacles);
    double pathLoss;
    double shadowingStd;
    if (isLOS)
    {
        pathLoss = LosPathLoss(distance3D, distance2D, config.frequencyHz, hBS, hUT, h);
        const double dBP = 2.0 * kPi * hBS * hUT * config.frequencyHz / C;
        shadowingStd = (distance2D <= dBP) ? 4.0 : 6.0;
    }
    else
    {
        pathLoss = NlosPathLoss(distance3D, distance2D, config.frequencyHz, hBS, hUT, h, W);
        shadowingStd = 8.0;
    }

    double shadowing = 0.0;
    if (config.includeShadowing)
    {
        std::normal_distribution<double> dist(0.0, shadowingStd);
        shadowing = dist(rng_);
    }

    double rxPower = config.txPowerDbm + config.txAntennaGainDbi +
                     config.rxAntennaGainDbi - pathLoss + shadowing;
    return std::clamp(rxPower, -150.0, config.txPowerDbm);
}

double HybridModel::CalculateReceivedPower(
    const ignition::math::Vector3d& txPos,
    const ignition::math::Vector3d& rxPos,
    const std::vector<Obstacle>& obstacles,
    const PropagationConfig& config)
{
    // Use 3GPP for base path loss, ray tracing for multipath enhancement
    double umiPower = umiModel_.CalculateReceivedPower(txPos, rxPos, obstacles, config);
    
    // Only use ray tracing enhancement in NLOS conditions
    if (!IPropagationModel::IsLineOfSight(txPos, rxPos, obstacles))
    {
        double rayPower = rayModel_.CalculateReceivedPower(txPos, rxPos, obstacles, config);
        
        // Take the better of the two (ray tracing might find reflection paths)
        return std::max(umiPower, rayPower);
    }
    
    return umiPower;
}

// ============================================================================
// Factory
// ============================================================================

double GnbReceivedPowerDbm(IPropagationModel& model,
                           const ignition::math::Vector3d& gnbPos,
                           double txPowerDbm, double txGainDbi, double frequencyHz,
                           const AntennaPattern& pattern,
                           const ignition::math::Vector3d& rxPos,
                           const std::vector<Obstacle>& obstacles,
                           const PropagationConfig& baseConfig)
{
    PropagationConfig gnbConfig = baseConfig;
    gnbConfig.txPowerDbm = txPowerDbm;
    gnbConfig.txAntennaGainDbi = txGainDbi;
    gnbConfig.frequencyHz = frequencyHz;
    gnbConfig.txHeightM = gnbPos.Z();

    double signalDbm = model.CalculateReceivedPower(gnbPos, rxPos, obstacles, gnbConfig);
    if (pattern.enabled)
        signalDbm = std::max(-150.0, signalDbm + AntennaPatternGainDb(pattern, gnbPos, rxPos));
    return signalDbm;
}

bool ParsePropagationModelName(const std::string& name, PropagationModel& model)
{
    if (name == "free_space" || name == "fspl")
        model = PropagationModel::FREE_SPACE;
    else if (name == "3gpp_umi" || name == "umi")
        model = PropagationModel::THREE_GPP_UMI;
    else if (name == "3gpp_uma" || name == "uma")
        model = PropagationModel::THREE_GPP_UMA;
    else if (name == "ray_tracing" || name == "raytracing")
        model = PropagationModel::RAY_TRACING;
    else if (name == "hybrid")
        model = PropagationModel::HYBRID;
    else if (name == "3gpp_rma" || name == "rma")
        model = PropagationModel::THREE_GPP_RMA;
    else
        return false;
    return true;
}

std::string PropagationModelToken(PropagationModel model)
{
    switch (model)
    {
        case PropagationModel::FREE_SPACE: return "free_space";
        case PropagationModel::THREE_GPP_UMI: return "3gpp_umi";
        case PropagationModel::THREE_GPP_UMA: return "3gpp_uma";
        case PropagationModel::RAY_TRACING: return "ray_tracing";
        case PropagationModel::HYBRID: return "hybrid";
        case PropagationModel::THREE_GPP_RMA: return "3gpp_rma";
        default: return "unknown";
    }
}

std::unique_ptr<IPropagationModel> PropagationModelFactory::Create(PropagationModel type)
{
    switch (type)
    {
        case PropagationModel::FREE_SPACE:
            return std::make_unique<FreeSpaceModel>();
        case PropagationModel::THREE_GPP_UMI:
            return std::make_unique<ThreeGPPUMiModel>();
        case PropagationModel::THREE_GPP_UMA:
            return std::make_unique<ThreeGPPUMaModel>();
        case PropagationModel::RAY_TRACING:
            return std::make_unique<RayTracingModel>();
        case PropagationModel::HYBRID:
            return std::make_unique<HybridModel>();
        case PropagationModel::THREE_GPP_RMA:
            return std::make_unique<ThreeGPPRMaModel>();
        default:
            return std::make_unique<FreeSpaceModel>();
    }
}

std::string PropagationModelFactory::GetModelName(PropagationModel type)
{
    switch (type)
    {
        case PropagationModel::FREE_SPACE: return "Free Space (FSPL)";
        case PropagationModel::THREE_GPP_UMI: return "3GPP UMi (TR 38.901)";
        case PropagationModel::THREE_GPP_UMA: return "3GPP UMa (TR 38.901)";
        case PropagationModel::RAY_TRACING: return "Ray Tracing";
        case PropagationModel::HYBRID: return "Hybrid (3GPP + Ray Tracing)";
        case PropagationModel::THREE_GPP_RMA: return "3GPP RMa (TR 38.901)";
        default: return "Unknown";
    }
}

std::vector<PropagationModel> PropagationModelFactory::GetAvailableModels()
{
    return {
        PropagationModel::FREE_SPACE,
        PropagationModel::THREE_GPP_UMI,
        PropagationModel::THREE_GPP_UMA,
        PropagationModel::RAY_TRACING,
        PropagationModel::HYBRID,
        PropagationModel::THREE_GPP_RMA
    };
}

}  // namespace heatmap_plugin