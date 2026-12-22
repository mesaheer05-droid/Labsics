#include "raylib.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>
#include<cstdlib>
#if defined(__EMSCRIPTEN__)
#include<emscripten/emscripten.h>
#endif
// ============================================================================
// Math & SI Coordinate Helpers (World space: +X right, +Y up, units in meters)
// ============================================================================
struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
    Vec2 operator/(float s) const { return (std::fabs(s) > 1e-6f) ? Vec2{x / s, y / s} : Vec2{0, 0}; }
    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }

    float LengthSq() const { return x * x + y * y; }
    float Length() const { return std::sqrt(x * x + y * y); }
    float Dot(const Vec2& o) const { return x * o.x + y * o.y; }
};

static constexpr int SCREEN_W = 1280;
static constexpr int SCREEN_H = 800;
static constexpr int TOP_BAR_H = 52;
static constexpr int PANEL_W = 368;
static constexpr int VIEW_W = SCREEN_W - PANEL_W;
static constexpr int VIEW_H = SCREEN_H - TOP_BAR_H;

static constexpr float PIXELS_PER_METER = 48.0f;
static constexpr float WORLD_W = static_cast<float>(VIEW_W) / PIXELS_PER_METER;
static constexpr float WORLD_H = static_cast<float>(VIEW_H) / PIXELS_PER_METER;
static constexpr float FLOOR_MARGIN_PX = 36.0f;
static constexpr float FIXED_DT = 1.0f / 120.0f;
static constexpr float PI_F = 3.14159265f;
static constexpr float RAMP_X0 = 1.2f;

inline Vector2 WorldToScreen(Vec2 w) {
    return {
        w.x * PIXELS_PER_METER,
        static_cast<float>(SCREEN_H) - FLOOR_MARGIN_PX - w.y * PIXELS_PER_METER
    };
}

inline Vec2 ScreenToWorld(Vector2 s) {
    return {
        s.x / PIXELS_PER_METER,
        (static_cast<float>(SCREEN_H) - FLOOR_MARGIN_PX - s.y) / PIXELS_PER_METER
    };
}

inline float MassToRadius(float mass) {
    return std::clamp(0.28f + 0.085f * std::sqrt(mass), 0.30f, 0.78f);
}

// ============================================================================
// Physics Entities, Ramp Geometry & Telemetry
// ============================================================================
enum class ShapeType {
    Disc = 0,
    Block = 1
};

enum class LabMode {
    FreeFall = 0,
    Projectile = 1,
    ForcesFriction = 2,
    InclinedRamp = 3,
    Collisions = 4
};

struct RampGeom {
    Vec2 top;      // Top-left apex of the slope
    Vec2 bot;      // Bottom-right foot on y = 0
    Vec2 tangent;  // Unit vector pointing down-ramp
    Vec2 normal;   // Unit vector pointing outward (up-right)
    float length;  // Slope length (m)
    float angleRad;
};

struct Body {
    std::string name;
    ShapeType shape = ShapeType::Disc;
    Vec2 pos;
    Vec2 vel;
    Vec2 acc;

    float mass = 2.0f;        // kg
    float radius = 0.42f;     // meters (radius for Disc, half-height for Block)
    float angle = 0.0f;       // radians (clockwise visual spin for Disc, tilt for Block)
    float omega = 0.0f;       // rad/s (clockwise positive)
    float restitution = 0.7f; // [0..1]
    float muStatic = 0.40f;
    float muKinetic = 0.30f;
    Color color = SKYBLUE;

    bool isStatic = false;
    bool onGround = false;
    bool onRamp = false;
    bool isRollingNoSlip = false;

    // Diagnostic forces for Free Body Diagram rendering
    Vec2 fGravity;
    Vec2 fDrag;
    Vec2 fApplied;
    Vec2 fNormal;
    Vec2 fFriction;
    Vec2 fNet;

    std::deque<Vec2> trail;
};

struct GraphSample {
    float speed;
    float accel;
};

// ============================================================================
// Simulation World
// ============================================================================
struct PhysicsLab {
    LabMode mode = LabMode::InclinedRamp;
    std::vector<Body> bodies;
    int selectedIdx = 0;

    // Environment & interactive parameters
    float gravity = 9.81f;       // m/s^2
    float airDragCoeff = 0.0f;   // kg/m
    float restitution = 0.65f;
    float frictionMu = 0.25f;
    float appliedForce = 0.0f;   // N (horizontal on floor, along-slope on ramp)
    float spawnMass = 4.0f;      // kg
    ShapeType defaultShape = ShapeType::Block;
    //float spawnMass = 4.0f;     
    //ShapeType defaultShape = ShapeType::Block;
    int spawnCount = 3;          
    // Inclined ramp settings
    bool rampEnabled = true;
    float rampAngleDeg = 30.0f;

    // Projectile launcher controls
    float launchSpeed = 13.5f;
    float launchAngleDeg = 48.0f;

    // Playback state
    bool paused = false;
    float timeScale = 1.0f;
    float simTime = 0.0f;
    float accumulator = 0.0f;

    // Visualization toggles
    bool showVel = true;
    bool showAcc = true;
    bool showNetForce = true;
    bool showFBD = true;
    bool showTrails = true;

    // Mouse slingshot state
    // Mouse interaction state
    bool isDraggingBody = false; // Shift + LMB: slingshot launch
    bool isMovingBody = false;   // LMB: direct grab & move
    int draggedIdx = -1;
    Vector2 dragCurrentScreen = {0, 0};
    Vec2 moveGrabOffset = {0.0f, 0.0f};

    // Telemetry history
    std::deque<GraphSample> graph;
    float graphSampleTimer = 0.0f;

    RampGeom GetRamp() const {
        float rad = rampAngleDeg * PI_F / 180.0f;
        float cosA = std::cos(rad);
        float sinA = std::sin(rad);

        // Fit ramp cleanly inside viewport with flat runout on the right
        float maxLenX = (WORLD_W - RAMP_X0 - 3.0f) / std::max(0.10f, cosA);
        float maxLenY = (WORLD_H - 2.2f) / std::max(0.08f, sinA);
        float len = std::min({12.0f, maxLenX, maxLenY});

        RampGeom r;
        r.angleRad = rad;
        r.length = len;
        r.top = {RAMP_X0, len * sinA};
        r.bot = {RAMP_X0 + len * cosA, 0.0f};
        r.tangent = {cosA, -sinA};
        r.normal = {sinA, cosA};
        return r;
    }

    void ClearTelemetry() {
        graph.clear();
        simTime = 0.0f;
        accumulator = 0.0f;
        graphSampleTimer = 0.0f;
    }

    void PlaceBodyOnRamp(Body& b, float distFromTop = 1.3f) {
        RampGeom ramp = GetRamp();
        float s = std::clamp(distFromTop, b.radius + 0.2f, ramp.length - b.radius - 0.5f);
        b.pos = ramp.top + ramp.tangent * s + ramp.normal * b.radius;
        b.vel = {0.0f, 0.0f};
        b.acc = {0.0f, 0.0f};
        b.omega = 0.0f;
        b.angle = (b.shape == ShapeType::Block) ? ramp.angleRad : 0.0f;
        b.onRamp = true;
        b.onGround = false;
        b.trail.clear();
    }

    void SyncSelectedProperties() {
        if (selectedIdx >= 0 && selectedIdx < static_cast<int>(bodies.size())) {
            spawnMass = bodies[selectedIdx].mass;
            defaultShape = bodies[selectedIdx].shape;
        }
    }
    void DeleteSelectedBody() {
        if (selectedIdx < 0 || selectedIdx >= static_cast<int>(bodies.size())) return;

        bodies.erase(bodies.begin() + selectedIdx);
        isMovingBody = false;
        isDraggingBody = false;
        draggedIdx = -1;
        graph.clear();

        if (bodies.empty()) {
            selectedIdx = -1;
        } else {
            selectedIdx = std::min(selectedIdx, static_cast<int>(bodies.size()) - 1);
            SyncSelectedProperties();
        }
    }
    void SpawnCustomBodies(int count, ShapeType shape) {
        float r = MassToRadius(spawnMass);
        float stepX = (shape == ShapeType::Block) ? (r * 2.8f) : (r * 2.3f);
        float stepY = r * 2.4f;
        RampGeom ramp = GetRamp();

        // Start past any bodies already sitting on the ramp to prevent overlap
        float rampS = r + 0.3f;
        if (rampEnabled) {
            for (const auto& existing : bodies) {
                if (existing.onRamp) {
                    float es = (existing.pos - ramp.top).Dot(ramp.tangent);
                    rampS = std::max(rampS, es + existing.radius + r + 0.25f);
                }
            }
        }

        int gridIdx = 0;
        float startX = rampEnabled ? std::min(ramp.bot.x + r + 0.5f, WORLD_W - r - 1.0f) : 1.6f;
        float availW = std::max(stepX, (WORLD_W - r - 0.5f) - startX);
        int cols = std::max(1, static_cast<int>(availW / stepX));

        for (int i = 0; i < count; ++i) {
            Body b;
            b.shape = shape;
            b.mass = spawnMass;
            b.radius = r;
            b.restitution = restitution;
            b.muKinetic = frictionMu;
            b.muStatic = (frictionMu > 0.0f) ? (frictionMu + 0.10f) : 0.0f;
            b.name = (shape == ShapeType::Disc ? "Disc #" : "Block #") +
                     std::to_string(bodies.size() + 1);
            b.color = ColorFromHSV(static_cast<float>((bodies.size() * 67) % 360), 0.72f, 0.92f);

            if (rampEnabled && rampS <= ramp.length - r - 0.6f) {
                PlaceBodyOnRamp(b, rampS);
                rampS += stepX;
            } else {
                int col = gridIdx % cols;
                int row = gridIdx / cols;
                float x = startX + col * stepX;
                float y = (mode == LabMode::FreeFall)
                              ? std::max(r + 0.2f, WORLD_H - 1.6f - row * stepY)
                              : std::min(WORLD_H - r - 0.4f, r + 0.05f + row * stepY);
                b.pos = {std::clamp(x, r + 0.1f, WORLD_W - r - 0.1f), y};
                ++gridIdx;
            }

            bodies.push_back(b);
        }

        if (!bodies.empty()) {
            selectedIdx = static_cast<int>(bodies.size()) - 1;
            defaultShape = shape;
        }
    }
    void SetupDiscVsBlockRace() {
        rampEnabled = true;
        bodies.clear();
        ClearTelemetry();
        paused = true;

        Body block;
        block.name = "Rectangular Block";
        block.shape = ShapeType::Block;
        block.mass = spawnMass;
        block.radius = MassToRadius(spawnMass);
        block.restitution = 0.1f;
        block.color = Color{52, 211, 153, 255};
        PlaceBodyOnRamp(block, 1.0f);
        bodies.push_back(block);

        Body disc;
        disc.name = "Circular Disc";
        disc.shape = ShapeType::Disc;
        disc.mass = spawnMass;
        disc.radius = MassToRadius(spawnMass);
        disc.restitution = 0.1f;
        disc.color = Color{56, 189, 248, 255};
        PlaceBodyOnRamp(disc, 2.8f);
        bodies.push_back(disc);

        selectedIdx = 0;
    }

    void LoadPreset(LabMode newMode) {
        mode = newMode;
        bodies.clear();
        ClearTelemetry();
        isDraggingBody = false;
        isMovingBody = false;
        draggedIdx = -1;

        if (mode == LabMode::FreeFall) {
            rampEnabled = false;
            gravity = 9.81f;
            airDragCoeff = 0.0f;
            restitution = 0.65f;
            frictionMu = 0.25f;
            appliedForce = 0.0f;
            paused = true;

            Body light;
            light.name = "Light Disc (1 kg)";
            light.shape = ShapeType::Disc;
            light.pos = {WORLD_W * 0.35f, WORLD_H - 2.0f};
            light.mass = 1.0f;
            light.radius = MassToRadius(light.mass);
            light.restitution = restitution;
            light.color = Color{56, 189, 248, 255};
            bodies.push_back(light);

            Body heavy;
            heavy.name = "Heavy Block (10 kg)";
            heavy.shape = ShapeType::Block;
            heavy.pos = {WORLD_W * 0.65f, WORLD_H - 2.0f};
            heavy.mass = 10.0f;
            heavy.radius = MassToRadius(heavy.mass);
            heavy.restitution = restitution;
            heavy.color = Color{251, 146, 60, 255};
            bodies.push_back(heavy);
            selectedIdx = 0;
        }
        else if (mode == LabMode::Projectile) {
            rampEnabled = false;
            gravity = 9.81f;
            airDragCoeff = 0.0f;
            restitution = 0.45f;
            frictionMu = 0.35f;
            appliedForce = 0.0f;
            launchSpeed = 13.5f;
            launchAngleDeg = 48.0f;
            spawnMass = 2.0f;
            defaultShape = ShapeType::Disc;
            paused = false;
            FireProjectile();
        }
        else if (mode == LabMode::ForcesFriction) {
            rampEnabled = false;
            gravity = 9.81f;
            airDragCoeff = 0.0f;
            restitution = 0.1f;
            frictionMu = 0.30f;
            appliedForce = 20.0f;
            paused = false;

            Body crate;
            crate.name = "Test Block";
            crate.shape = ShapeType::Block;
            crate.mass = 4.0f;
            crate.radius = MassToRadius(crate.mass);
            crate.pos = {3.0f, crate.radius};
            crate.restitution = 0.1f;
            crate.color = Color{52, 211, 153, 255};
            bodies.push_back(crate);
            selectedIdx = 0;
        }
        else if (mode == LabMode::InclinedRamp) {
            rampEnabled = true;
            rampAngleDeg = 30.0f;
            gravity = 9.81f;
            airDragCoeff = 0.0f;
            restitution = 0.10f;
            frictionMu = 0.25f;
            appliedForce = 0.0f;
            paused = true; // Paused so students can pick Mass, Shape, and Angle before dropping

            Body b;
            b.name = (defaultShape == ShapeType::Block) ? "Ramp Block" : "Ramp Disc";
            b.shape = defaultShape;
            b.mass = 4.0f;
            b.radius = MassToRadius(b.mass);
            b.restitution = restitution;
            b.color = Color{52, 211, 153, 255};
            PlaceBodyOnRamp(b, 1.4f);
            bodies.push_back(b);
            selectedIdx = 0;
        }
        else if (mode == LabMode::Collisions) {
            rampEnabled = false;
            gravity = 0.0f;
            airDragCoeff = 0.0f;
            restitution = 1.0f;
            frictionMu = 0.0f;
            appliedForce = 0.0f;
            paused = false;

            Body a;
            a.name = "Disc A (2 kg)";
            a.shape = ShapeType::Disc;
            a.pos = {4.0f, WORLD_H * 0.45f};
            a.vel = {6.0f, 0.0f};
            a.mass = 2.0f;
            a.radius = MassToRadius(a.mass);
            a.restitution = restitution;
            a.color = Color{96, 165, 250, 255};
            bodies.push_back(a);

            Body b;
            b.name = "Block B (4 kg)";
            b.shape = ShapeType::Block;
            b.pos = {12.5f, WORLD_H * 0.45f};
            b.vel = {-2.0f, 0.0f};
            b.mass = 4.0f;
            b.radius = MassToRadius(b.mass);
            b.restitution = restitution;
            b.color = Color{244, 114, 182, 255};
            bodies.push_back(b);
            selectedIdx = 0;
        }

        SyncSelectedProperties();
    }

    void FireProjectile() {
        bodies.clear();
        ClearTelemetry();
        float rad = launchAngleDeg * PI_F / 180.0f;
        Body proj;
        proj.name = (defaultShape == ShapeType::Disc) ? "Projectile Disc" : "Projectile Block";
        proj.shape = defaultShape;
        proj.mass = spawnMass;
        proj.radius = MassToRadius(spawnMass);
        proj.pos = {1.2f, proj.radius + 0.05f};
        proj.vel = {launchSpeed * std::cos(rad), launchSpeed * std::sin(rad)};
        proj.restitution = restitution;
        proj.color = Color{250, 204, 21, 255};
        bodies.push_back(proj);
        selectedIdx = 0;
        paused = false;
    }

    // Apply contact normal + friction (handles both sliding Blocks and rolling Discs)
    void SolveSurfaceContact(Body& b, Vec2 surfNormal, Vec2 surfTangent, float dt) {
        Vec2 fExt = b.fGravity + b.fDrag + b.fApplied;
        float fNormComp = fExt.Dot(surfNormal);
        float fTangComp = fExt.Dot(surfTangent);

        if (fNormComp >= 0.0f) return;

        float normalMag = -fNormComp;
        b.fNormal = surfNormal * normalMag;

        float maxStatic = b.muStatic * normalMag;
        float maxKinetic = b.muKinetic * normalMag;
        float vTang = b.vel.Dot(surfTangent);

        if (b.shape == ShapeType::Block) {
            // Sliding Rectangular Block: static vs kinetic friction
            b.isRollingNoSlip = false;
            if (std::fabs(vTang) < 0.05f && std::fabs(fTangComp) <= maxStatic) {
                b.fFriction = surfTangent * (-fTangComp);
                b.vel -= surfTangent * vTang; // Hold stationary along surface
            } else if (std::fabs(vTang) >= 0.05f) {
                float dir = (vTang > 0.0f) ? 1.0f : -1.0f;
                b.fFriction = surfTangent * (-dir * maxKinetic);
            } else {
                float dir = (fTangComp > 0.0f) ? 1.0f : -1.0f;
                b.fFriction = surfTangent * (-dir * maxKinetic);
            }
        } else {
            // Solid Circular Disc (I = 0.5 * m * r^2): rolling without slipping vs slipping
            if (maxStatic <= 1e-5f) {
                b.isRollingNoSlip = false;
                b.fFriction = {0.0f, 0.0f};
                return;
            }

            float vSlip = vTang - b.omega * b.radius;
            float fReqNoSlip = fTangComp / 3.0f; // From f = (I/r^2)/(m + I/r^2) * F_t

            if (std::fabs(vSlip) < 0.15f && std::fabs(fReqNoSlip) <= maxStatic) {
                // Pure rolling without slipping: a_t = (2/3) * F_t / m
                b.isRollingNoSlip = true;
                b.fFriction = surfTangent * (-fReqNoSlip);
                b.omega = vTang / b.radius;
            } else {
                // Slipping while spinning: kinetic friction provides torque tau = f * r
                b.isRollingNoSlip = false;
                float fDir = 0.0f;
                if (std::fabs(vSlip) >= 0.15f) {
                    fDir = (vSlip > 0.0f) ? -1.0f : 1.0f;
                } else {
                    fDir = (fTangComp >= 0.0f) ? -1.0f : 1.0f;
                }
                b.fFriction = surfTangent * (fDir * maxKinetic);
                // Torque opposes slip: friction pointing against +t spins disc clockwise (+omega)
                float alpha = (-2.0f * fDir * maxKinetic) / (b.mass * b.radius);
                b.omega += alpha * dt;
            }
        }
    }

    void StepPhysics(float dt) {
        simTime += dt;
        RampGeom ramp = GetRamp();

        // Keyboard push on selected body
        float keyForceX = 0.0f;
        float keyForceY = 0.0f;
        if (IsKeyDown(KEY_RIGHT) || IsKeyDown(KEY_D)) keyForceX += 35.0f;
        if (IsKeyDown(KEY_LEFT) || IsKeyDown(KEY_A)) keyForceX -= 35.0f;
        if (IsKeyDown(KEY_UP) || IsKeyDown(KEY_W)) keyForceY += 45.0f;

        for (size_t i = 0; i < bodies.size(); ++i) {
            Body& b = bodies[i];
           if (b.isStatic || ((isDraggingBody || isMovingBody) && draggedIdx == static_cast<int>(i))) {
                b.acc = {0, 0};
                b.fNet = {0, 0};
                continue;
            }

            b.restitution = restitution;
            b.muKinetic = frictionMu;
            b.muStatic = (frictionMu > 0.0f) ? (frictionMu + 0.10f) : 0.0f;

            bool wasOnRamp = b.onRamp;
            b.onRamp = false;
            b.onGround = false;
            b.isRollingNoSlip = false;

            // Detect current contact surface (Ramp vs Floor)
            if (rampEnabled) {
                Vec2 rel = b.pos - ramp.top;
                float s = rel.Dot(ramp.tangent);
                float d = rel.Dot(ramp.normal);
                float sTransition = ramp.length - b.radius * std::tan(ramp.angleRad * 0.5f);

                if (s >= -0.05f && s <= sTransition && d <= b.radius + 0.015f &&
                    d >= -b.radius * 1.2f) {
                    float vNorm = b.vel.Dot(ramp.normal);
                    if (vNorm <= 0.08f) b.onRamp = true;
                }
            }
            if (!b.onRamp && b.pos.y <= b.radius + 0.01f && b.vel.y <= 0.08f) {
                b.onGround = true;
            }

            // 1. Gravity
            b.fGravity = {0.0f, -b.mass * gravity};

            // 2. Quadratic Air Drag
            float speed = b.vel.Length();
            b.fDrag = (airDragCoeff > 0.0f && speed > 1e-4f)
                          ? (b.vel * (-airDragCoeff * speed))
                          : Vec2{0.0f, 0.0f};

            // 3. Applied Force (slider + keyboard push on selected body)
            b.fApplied = {0.0f, 0.0f};
            if (static_cast<int>(i) == selectedIdx) {
                float totalPush = appliedForce + keyForceX;
                if (b.onRamp) {
                    // Push parallel to ramp slope
                    b.fApplied += ramp.tangent * totalPush;
                } else {
                    b.fApplied.x += totalPush;
                }
                b.fApplied.y += keyForceY;
            }

            // 4. Normal & Friction Forces
            b.fNormal = {0.0f, 0.0f};
            b.fFriction = {0.0f, 0.0f};
            if (b.onRamp) {
                SolveSurfaceContact(b, ramp.normal, ramp.tangent, dt);
            } else if (b.onGround) {
                SolveSurfaceContact(b, {0.0f, 1.0f}, {1.0f, 0.0f}, dt);
            }

            // 5. Newton's Second Law: a = F_net / m
            b.fNet = b.fGravity + b.fDrag + b.fApplied + b.fNormal + b.fFriction;
            b.acc = b.fNet / b.mass;

            // 6. Semi-Implicit Euler Integration
            Vec2 prevVel = b.vel;
            b.vel += b.acc * dt;

            // Prevent kinetic friction from reversing velocity past zero in a single tick
            if (b.shape == ShapeType::Block && std::fabs(b.fApplied.Length()) < 1e-4f) {
                if (b.onGround && prevVel.x * b.vel.x < 0.0f) b.vel.x = 0.0f;
                if (b.onRamp) {
                    float vtPrev = prevVel.Dot(ramp.tangent);
                    float vtNow = b.vel.Dot(ramp.tangent);
                    if (vtPrev * vtNow < 0.0f) b.vel -= ramp.tangent * vtNow;
                }
            }

            b.pos += b.vel * dt;

            // Update visual rotation
            if (b.shape == ShapeType::Disc) {
                if (b.isRollingNoSlip) {
                    float vTang = b.onRamp ? b.vel.Dot(ramp.tangent) : b.vel.x;
                    b.omega = vTang / b.radius;
                }
                b.angle += b.omega * dt;
            } else {
                // Rectangular block aligns smoothly to the surface
                float targetAngle = b.onRamp ? ramp.angleRad : 0.0f;
                b.angle += (targetAngle - b.angle) * std::min(1.0f, dt * 18.0f);
                b.omega = 0.0f;
            }

            // 7. Ramp Collider Resolution
            if (rampEnabled) {
                Vec2 rel = b.pos - ramp.top;
                float s = rel.Dot(ramp.tangent);
                float d = rel.Dot(ramp.normal);
                float sTransition = ramp.length - b.radius * std::tan(ramp.angleRad * 0.5f);

                // Sloped top face of ramp
                if (s >= -0.05f && s <= sTransition && d < b.radius && d > -b.radius * 1.5f) {
                    b.pos += ramp.normal * (b.radius - d);
                    float vn = b.vel.Dot(ramp.normal);
                    if (vn < 0.0f) {
                        if (vn < -0.25f) {
                            b.vel -= ramp.normal * ((1.0f + b.restitution) * vn);
                        } else {
                            b.vel -= ramp.normal * vn;
                        }
                    }
                    b.onRamp = true;
                    if (b.shape == ShapeType::Block) b.angle = ramp.angleRad;
                }
                // Vertical left back wall of ramp
                else if (b.pos.x < RAMP_X0 && b.pos.x + b.radius > RAMP_X0 &&
                         b.pos.y < ramp.top.y && b.pos.y > 0.0f) {
                    b.pos.x = RAMP_X0 - b.radius;
                    if (b.vel.x > 0.0f) b.vel.x = -b.vel.x * b.restitution;
                }
            }

            // 8. World Boundaries (Floor, Ceiling, Left/Right Walls)
            float floorY = b.radius;
            float ceilY = WORLD_H - b.radius - 0.1f;
            float leftX = b.radius;
            float rightX = WORLD_W - b.radius;

            if (b.pos.y < floorY) {
                b.pos.y = floorY;
                if (wasOnRamp && b.vel.x > 0.0f) {
                    // Smooth fillet transition from ramp bottom onto flat floor
                    float totalSpeed = b.vel.Length();
                    b.vel = {totalSpeed, 0.0f};
                } else if (b.vel.y < -0.25f) {
                    b.vel.y = -b.vel.y * b.restitution;
                } else {
                    b.vel.y = 0.0f;
                }
                if (b.shape == ShapeType::Block) b.angle = 0.0f;
            } else if (b.pos.y > ceilY) {
                b.pos.y = ceilY;
                if (b.vel.y > 0.0f) b.vel.y = -b.vel.y * b.restitution;
            }

            if (b.pos.x < leftX) {
                b.pos.x = leftX;
                if (b.vel.x < 0.0f) b.vel.x = -b.vel.x * b.restitution;
            } else if (b.pos.x > rightX) {
                b.pos.x = rightX;
                if (b.vel.x > 0.0f) b.vel.x = -b.vel.x * b.restitution;
            }

            // Motion trail
            if (b.trail.empty() || (b.pos - b.trail.back()).Length() > 0.12f) {
                b.trail.push_back(b.pos);
                if (b.trail.size() > 140) b.trail.pop_front();
            }
        }

        // 9. Body-Body Impulse Collisions
        for (size_t i = 0; i < bodies.size(); ++i) {
            for (size_t j = i + 1; j < bodies.size(); ++j) {
                Body& a = bodies[i];
                Body& b = bodies[j];
                if (a.isStatic && b.isStatic) continue;

                Vec2 delta = b.pos - a.pos;
                float dist = delta.Length();
                float minDist = a.radius + b.radius;

                if (dist < minDist && dist > 1e-5f) {
                    Vec2 normal = delta / dist;
                    float penetration = minDist - dist;

                    float invMa = a.isStatic ? 0.0f : (1.0f / a.mass);
                    float invMb = b.isStatic ? 0.0f : (1.0f / b.mass);
                    float invSum = invMa + invMb;

                    if (invSum > 0.0f) {
                        a.pos -= normal * (penetration * (invMa / invSum));
                        b.pos += normal * (penetration * (invMb / invSum));
                    }

                    Vec2 relVel = b.vel - a.vel;
                    float velAlongNormal = relVel.Dot(normal);
                    if (velAlongNormal < 0.0f && invSum > 0.0f) {
                        float e = std::min(a.restitution, b.restitution);
                        float impulseMag = -(1.0f + e) * velAlongNormal / invSum;
                        Vec2 impulse = normal * impulseMag;
                        a.vel -= impulse * invMa;
                        b.vel += impulse * invMb;
                    }
                }
            }
        }

        // 10. Sample telemetry graph at ~30 Hz
        graphSampleTimer += dt;
        if (graphSampleTimer >= 1.0f / 30.0f) {
            graphSampleTimer = 0.0f;
            if (selectedIdx >= 0 && selectedIdx < static_cast<int>(bodies.size())) {
                const Body& sb = bodies[selectedIdx];
                graph.push_back({sb.vel.Length(), sb.acc.Length()});
                if (graph.size() > 160) graph.pop_front();
            }
        }
    }
};

// ============================================================================
// Minimal Immediate-Mode UI Widgets (Pure raylib, compatible with 4.x & 5.x)
// ============================================================================
static int gActiveSliderId = -1;
static float gScale = 1.0f;
static float gOffsetX = 0.0f;
static float gOffsetY = 0.0f;

static void UpdateViewportScale() {
    float sw = static_cast<float>(GetScreenWidth());
    float sh = static_cast<float>(GetScreenHeight());
    gScale = std::max(0.01f, std::min(sw / SCREEN_W, sh / SCREEN_H));
    gOffsetX = (sw - SCREEN_W * gScale) * 0.5f;
    gOffsetY = (sh - SCREEN_H * gScale) * 0.5f;
}

static Vector2 GetVirtualMouse() {
    Vector2 m = GetMousePosition();
    return {(m.x - gOffsetX) / gScale, (m.y - gOffsetY) / gScale};
}
static Font gFont = {0};
static bool gCustomFontLoaded = false;

static float gFontScale = 1.25f; // 1.0f = default, 1.20f = 20% larger

static void DrawTxt(const char* text, int x, int y, int fontSize, Color color) {
    DrawTextEx(gFont, text, {static_cast<float>(x), static_cast<float>(y)},
               static_cast<float>(fontSize) * gFontScale, 1.0f, color);
}

static int MeasureTxt(const char* text, int fontSize) {
    return static_cast<int>(
        MeasureTextEx(gFont, text, static_cast<float>(fontSize) * gFontScale, 1.0f).x);
}
static bool UiButton(Rectangle r, const char* label, bool active = false,
                     Color activeCol = Color{37, 99, 235, 255}, int fontSize = 13) {
    Vector2 m = GetVirtualMouse();
    bool hover = CheckCollisionPointRec(m, r);
    bool clicked = hover && IsMouseButtonPressed(MOUSE_LEFT_BUTTON);

    Color bg = active ? activeCol : (hover ? Color{51, 65, 85, 255} : Color{30, 41, 59, 255});
    Color border = active ? Color{147, 197, 253, 255} : Color{71, 85, 105, 255};
    DrawRectangleRec(r, bg);
    DrawRectangleLinesEx(r, 1.2f, border);

    int tw = MeasureTxt(label, fontSize);
    DrawTxt(label, static_cast<int>(r.x + (r.width - tw) * 0.5f),
        static_cast<int>(r.y + (r.height - fontSize * gFontScale) * 0.5f), fontSize, RAYWHITE);
    return clicked;
}

static bool UiToggle(Rectangle r, const char* label, bool* value, Color swatch) {
    Vector2 m = GetVirtualMouse();
    bool hover = CheckCollisionPointRec(m, r);
    bool changed = false;
    if (hover && IsMouseButtonPressed(MOUSE_LEFT_BUTTON)) {
        *value = !(*value);
        changed = true;
    }

    Color bg = *value ? Color{30, 41, 59, 255} : Color{15, 23, 42, 255};
    DrawRectangleRec(r, bg);
    DrawRectangleLinesEx(r, 1.2f, *value ? swatch : Color{51, 65, 85, 255});
    DrawCircle(static_cast<int>(r.x + 11), static_cast<int>(r.y + r.height * 0.5f), 4.0f,
               *value ? swatch : Color{71, 85, 105, 255});
    DrawTxt(label, static_cast<int>(r.x + 20),
        static_cast<int>(r.y + (r.height - 12 * gFontScale) * 0.5f), 12,
        *value ? RAYWHITE : Color{148, 163, 184, 255});
    return changed;
}

static bool UiSlider(int id, Rectangle r, const char* label, float* value, float minVal,
                     float maxVal, const char* unit, const char* fmt = "%.2f %s") {
    DrawTxt(label, static_cast<int>(r.x), static_cast<int>(r.y - 15), 12, Color{203, 213, 225, 255});
    const char* valText = TextFormat(fmt, *value, unit);
    int tw = MeasureTxt(valText, 12);
    DrawTxt(valText, static_cast<int>(r.x + r.width - tw), static_cast<int>(r.y - 15), 12,
             Color{125, 211, 252, 255});

    Rectangle hit = {r.x - 4, r.y - 6, r.width + 8, r.height + 12};
    Vector2 m = GetVirtualMouse();
    bool changed = false;

    if (IsMouseButtonPressed(MOUSE_LEFT_BUTTON) && CheckCollisionPointRec(m, hit)) {
        gActiveSliderId = id;
    }
    if (gActiveSliderId == id) {
        if (IsMouseButtonDown(MOUSE_LEFT_BUTTON)) {
            float t = std::clamp((m.x - r.x) / r.width, 0.0f, 1.0f);
            float nextVal = minVal + t * (maxVal - minVal);
            if (std::fabs(nextVal - *value) > 1e-4f) {
                *value = nextVal;
                changed = true;
            }
        } else {
            gActiveSliderId = -1;
        }
    }

    float norm = std::clamp((*value - minVal) / (maxVal - minVal), 0.0f, 1.0f);
    DrawRectangleRec(r, Color{30, 41, 59, 255});
    DrawRectangleRec({r.x, r.y, r.width * norm, r.height}, Color{56, 189, 248, 255});
    DrawCircle(static_cast<int>(r.x + r.width * norm), static_cast<int>(r.y + r.height * 0.5f),
               6.5f, RAYWHITE);
    return changed;
}

// ============================================================================
// Scene & Vector Rendering Helpers
// ============================================================================
static void DrawRotatedRectOutline(Vector2 center, float w, float h, float angleRad,
                                   float thick, Color col) {
    float c = std::cos(angleRad);
    float s = std::sin(angleRad);
    float hw = w * 0.5f;
    float hh = h * 0.5f;

    Vector2 corners[4] = {
        {center.x + (-hw * c - (-hh) * s), center.y + (-hw * s + (-hh) * c)},
        {center.x + ( hw * c - (-hh) * s), center.y + ( hw * s + (-hh) * c)},
        {center.x + ( hw * c - ( hh) * s), center.y + ( hw * s + ( hh) * c)},
        {center.x + (-hw * c - ( hh) * s), center.y + (-hw * s + ( hh) * c)}
    };
    for (int i = 0; i < 4; ++i) {
        DrawLineEx(corners[i], corners[(i + 1) % 4], thick, col);
    }
}

enum class VecStyle {
    Velocity, // Solid line + filled triangle
    Accel,    // Dashed line + double arrowhead
    NetForce, // Bold solid line + hollow triangle
    FBD       // Dotted line + open chevron
};

static void DrawStyledLine(Vector2 a, Vector2 b, float thick, Color color,
                           float dashLen, float gapLen) {
    if (dashLen <= 0.0f) {
        DrawLineEx(a, b, thick, color);
        return;
    }
    float dx = b.x - a.x;
    float dy = b.y - a.y;
    float dist = std::sqrt(dx * dx + dy * dy);
    if (dist < 1e-3f) return;

    Vector2 dir = {dx / dist, dy / dist};
    for (float d = 0.0f; d < dist; d += dashLen + gapLen) {
        float dEnd = std::min(d + dashLen, dist);
        DrawLineEx({a.x + dir.x * d, a.y + dir.y * d},
                   {a.x + dir.x * dEnd, a.y + dir.y * dEnd}, thick, color);
    }
}

static void DrawVectorArrow(Vector2 start, Vec2 worldVec, float pxPerUnit, Color color,
                            const char* tag, VecStyle style = VecStyle::Velocity) {
    float mag = worldVec.Length();
    if (mag < 0.05f) return;

    float lenPx = std::clamp(mag * pxPerUnit, 22.0f, 155.0f);
    Vec2 dir = worldVec / mag;
    Vector2 sDir = {dir.x, -dir.y};
    Vector2 perp = {-sDir.y, sDir.x};
    Vector2 end = {start.x + sDir.x * lenPx, start.y + sDir.y * lenPx};

    float headLen = (style == VecStyle::NetForce) ? 13.0f : 10.0f;
    float headHalfW = (style == VecStyle::NetForce) ? 6.5f : 5.0f;
    Vector2 base = {end.x - sDir.x * headLen, end.y - sDir.y * headLen};
    Vector2 left = {base.x - perp.x * headHalfW, base.y - perp.y * headHalfW};
    Vector2 right = {base.x + perp.x * headHalfW, base.y + perp.y * headHalfW};

    // 1. Shaft style
    if (style == VecStyle::Velocity) {
        DrawStyledLine(start, base, 2.8f, color, 0.0f, 0.0f);
        DrawTriangle(end, left, right, color);
    } else if (style == VecStyle::Accel) {
        DrawStyledLine(start, end, 2.4f, color, 8.0f, 5.0f);
        // Double chevron head (standard physics notation for acceleration)
        DrawLineEx(left, end, 2.4f, color);
        DrawLineEx(right, end, 2.4f, color);
        Vector2 end2 = {end.x - sDir.x * 7.0f, end.y - sDir.y * 7.0f};
        Vector2 base2 = {end2.x - sDir.x * headLen, end2.y - sDir.y * headLen};
        DrawLineEx({base2.x - perp.x * headHalfW, base2.y - perp.y * headHalfW}, end2, 2.4f, color);
        DrawLineEx({base2.x + perp.x * headHalfW, base2.y + perp.y * headHalfW}, end2, 2.4f, color);
    } else if (style == VecStyle::NetForce) {
        DrawStyledLine(start, base, 3.6f, color, 0.0f, 0.0f);
        // Hollow triangle head
        DrawLineEx(end, left, 2.4f, color);
        DrawLineEx(left, right, 2.4f, color);
        DrawLineEx(right, end, 2.4f, color);
    } else {
        // FBD component forces: dotted shaft + thin open chevron
        DrawStyledLine(start, end, 1.8f, color, 3.0f, 4.0f);
        DrawLineEx(left, end, 1.8f, color);
        DrawLineEx(right, end, 1.8f, color);
    }

    // 2. High-contrast label pill so tags remain legible over grid lines
    if (tag && tag[0] != '\0') {
        int tw = MeasureTxt(tag, 12);
        int tx = static_cast<int>(end.x + 6);
        int ty = static_cast<int>(end.y - 8);
        DrawRectangle(tx - 2, ty - 1, tw + 4, 14, Color{0, 0, 0, 210});
        DrawTxt(tag, tx, ty, 12, color);
    }
}

static void DrawBlueprintGrid() {
    DrawRectangle(0, TOP_BAR_H, VIEW_W, VIEW_H, Color{11, 17, 32, 255});

    for (int mx = 0; mx <= static_cast<int>(WORLD_W); ++mx) {
        Vector2 p = WorldToScreen({static_cast<float>(mx), 0.0f});
        bool major = (mx % 5 == 0);
        DrawLine(static_cast<int>(p.x), TOP_BAR_H, static_cast<int>(p.x),
                 SCREEN_H - static_cast<int>(FLOOR_MARGIN_PX),
                 major ? Color{30, 41, 59, 255} : Color{20, 29, 48, 255});
        if (mx > 0 && mx % 2 == 0) {
            DrawTxt(TextFormat("%dm", mx), static_cast<int>(p.x) - 10,
                     SCREEN_H - static_cast<int>(FLOOR_MARGIN_PX) + 8, 12,
                     Color{100, 116, 139, 255});
        }
    }

    for (int my = 0; my <= static_cast<int>(WORLD_H); ++my) {
        Vector2 p = WorldToScreen({0.0f, static_cast<float>(my)});
        bool major = (my % 5 == 0);
        DrawLine(0, static_cast<int>(p.y), VIEW_W, static_cast<int>(p.y),
                 major ? Color{30, 41, 59, 255} : Color{20, 29, 48, 255});
        if (my > 0 && my % 2 == 0) {
            DrawTxt(TextFormat("%dm", my), 6, static_cast<int>(p.y) - 6, 12,
                     Color{100, 116, 139, 255});
        }
    }

    int floorScreenY = SCREEN_H - static_cast<int>(FLOOR_MARGIN_PX);
    DrawRectangle(0, floorScreenY, VIEW_W, static_cast<int>(FLOOR_MARGIN_PX),
                  Color{23, 33, 52, 255});
    DrawLineEx({0, static_cast<float>(floorScreenY)},
               {static_cast<float>(VIEW_W), static_cast<float>(floorScreenY)},
               2.5f, Color{71, 85, 105, 255});
}

static void DrawInclinedRamp(const PhysicsLab& lab) {
    if (!lab.rampEnabled) return;
    RampGeom r = lab.GetRamp();

    Vector2 pTop = WorldToScreen(r.top);
    Vector2 pCorner = WorldToScreen({RAMP_X0, 0.0f});
    Vector2 pBot = WorldToScreen(r.bot);

    // Filled wedge (CCW in raylib screen space: top -> bottom-left -> bottom-right)
    DrawTriangle(pTop, pCorner, pBot, Color{30, 41, 59, 225});
    DrawLineEx(pTop, pCorner, 2.0f, Color{71, 85, 105, 255});
    DrawLineEx(pCorner, pBot, 2.0f, Color{71, 85, 105, 255});
    DrawLineEx(pTop, pBot, 3.2f, Color{148, 163, 184, 255});

    // Angle arc & label near bottom-right corner
    float arcR = 46.0f;
    int segs = 12;
    for (int i = 0; i < segs; ++i) {
        float a0 = PI_F + (r.angleRad * i) / segs;
        float a1 = PI_F + (r.angleRad * (i + 1)) / segs;
        Vector2 v0 = {pBot.x + std::cos(a0) * arcR, pBot.y + std::sin(a0) * arcR};
        Vector2 v1 = {pBot.x + std::cos(a1) * arcR, pBot.y + std::sin(a1) * arcR};
        DrawLineEx(v0, v1, 2.0f, Color{250, 204, 21, 220});
    }
    DrawTxt(TextFormat("%.1f deg", lab.rampAngleDeg),
             static_cast<int>(pBot.x - 108), static_cast<int>(pBot.y - 22), 13,
             Color{250, 204, 21, 255});

    // Ramp theory card in top-right of viewport
    if (lab.selectedIdx >= 0 && lab.selectedIdx < static_cast<int>(lab.bodies.size())) {
        const Body& sb = lab.bodies[lab.selectedIdx];
        float fgPar = sb.mass * lab.gravity * std::sin(r.angleRad);
        float fgPerp = sb.mass * lab.gravity * std::cos(r.angleRad);
        float fsMax = (lab.frictionMu > 0.0f ? (lab.frictionMu + 0.10f) : 0.0f) * fgPerp;
        float aTheory = 0.0f;
        const char* motionNote = "";

        if (sb.shape == ShapeType::Block) {
            if (fgPar <= fsMax) {
                aTheory = 0.0f;
                motionNote = "Block: Held by Static Friction";
            } else {
                aTheory = lab.gravity * (std::sin(r.angleRad) - lab.frictionMu * std::cos(r.angleRad));
                motionNote = "Block: Sliding (a = g(sin - mu*cos))";
            }
        } else {
            if (lab.frictionMu <= 1e-4f) {
                aTheory = lab.gravity * std::sin(r.angleRad);
                motionNote = "Disc: Frictionless Slide (a = g sin)";
            } else if (fgPar / 3.0f <= fsMax) {
                aTheory = (2.0f / 3.0f) * lab.gravity * std::sin(r.angleRad);
                motionNote = "Disc: Pure Rolling (a = 2/3 g sin)";
            } else {
                aTheory = lab.gravity * (std::sin(r.angleRad) - lab.frictionMu * std::cos(r.angleRad));
                motionNote = "Disc: Rolling + Slipping";
            }
        }

        Rectangle card = {static_cast<float>(VIEW_W - 314), TOP_BAR_H + 12.0f, 300.0f, 92.0f};
        DrawRectangleRec(card, Color{15, 23, 42, 225});
        DrawRectangleLinesEx(card, 1.2f, Color{71, 85, 105, 255});
        DrawTxt(TextFormat("RAMP FORCES (theta = %.1f deg):", lab.rampAngleDeg),
                 static_cast<int>(card.x + 10), static_cast<int>(card.y + 8), 12,
                 Color{250, 204, 21, 255});
        DrawTxt(TextFormat("mg sin = %.1f N   |   mg cos = %.1f N", fgPar, fgPerp),
                 static_cast<int>(card.x + 10), static_cast<int>(card.y + 27), 12, RAYWHITE);
        DrawTxt(TextFormat("Max Static f_s = %.1f N  |  Theory a = %.2f", fsMax, aTheory),
                 static_cast<int>(card.x + 10), static_cast<int>(card.y + 46), 12,
                 Color{125, 211, 252, 255});
        DrawTxt(motionNote, static_cast<int>(card.x + 10), static_cast<int>(card.y + 67), 12,
                 Color{52, 211, 153, 255});
    }
}

static void DrawProjectilePreview(const PhysicsLab& lab) {
    if (lab.mode != LabMode::Projectile || lab.gravity <= 0.01f) return;

    float rad = lab.launchAngleDeg * PI_F / 180.0f;
    float vx = lab.launchSpeed * std::cos(rad);
    float vy = lab.launchSpeed * std::sin(rad);
    Vec2 origin = {1.2f, MassToRadius(lab.spawnMass) + 0.05f};

    for (int step = 1; step <= 80; ++step) {
        float t = step * 0.06f;
        Vec2 p = {origin.x + vx * t, origin.y + vy * t - 0.5f * lab.gravity * t * t};
        if (p.y < 0.0f || p.x > WORLD_W) break;
        DrawCircleV(WorldToScreen(p), 2.2f, Color{250, 204, 21, 130});
    }

    float tFlight = (vy + std::sqrt(vy * vy + 2.0f * lab.gravity * origin.y)) / lab.gravity;
    float maxH = origin.y + (vy * vy) / (2.0f * lab.gravity);
    float range = vx * tFlight;

    Rectangle card = {14, TOP_BAR_H + 12, 275, 72};
    DrawRectangleRec(card, Color{15, 23, 42, 225});
    DrawRectangleLinesEx(card, 1.2f, Color{71, 85, 105, 255});
    DrawTxt("IDEAL THEORY (No Air Drag):", 24, TOP_BAR_H + 20, 12, Color{250, 204, 21, 255});
    DrawTxt(TextFormat("Range: %.2f m   |   Max H: %.2f m", range, maxH),
             24, TOP_BAR_H + 39, 13, RAYWHITE);
    DrawTxt(TextFormat("Flight Time: %.2f s   (ENTER to Fire)", tFlight),
             24, TOP_BAR_H + 58, 12, Color{148, 163, 184, 255});
}

static void DrawCollisionsSummary(const PhysicsLab& lab) {
    if (lab.mode != LabMode::Collisions) return;

    Vec2 totalP = {0, 0};
    float totalKE = 0.0f;
    for (const auto& b : lab.bodies) {
        totalP += b.vel * b.mass;
        totalKE += 0.5f * b.mass * b.vel.LengthSq();
    }

    Rectangle card = {14, TOP_BAR_H + 12, 316, 62};
    DrawRectangleRec(card, Color{15, 23, 42, 225});
    DrawRectangleLinesEx(card, 1.2f, Color{71, 85, 105, 255});
    DrawTxt("SYSTEM CONSERVATION:", 24, TOP_BAR_H + 19, 12, Color{244, 114, 182, 255});
    DrawTxt(TextFormat("Total Momentum p_x: %.2f kg*m/s", totalP.x),
             24, TOP_BAR_H + 36, 13, RAYWHITE);
    DrawTxt(TextFormat("Total Kinetic Energy: %.2f J  (e = %.2f)", totalKE, lab.restitution),
             24, TOP_BAR_H + 53, 12, Color{148, 163, 184, 255});
}

static void DrawTelemetryGraph(Rectangle box, const std::deque<GraphSample>& graph) {
    DrawRectangleRec(box, Color{13, 20, 38, 255});
    DrawRectangleLinesEx(box, 1.2f, Color{64, 86, 130, 255});

    Color velCol = Color{0, 212, 255, 255};
    Color accCol = Color{255, 214, 10, 255};

    int ly = static_cast<int>(box.y + 11);
    DrawLineEx({box.x + 8, static_cast<float>(ly)}, {box.x + 24, static_cast<float>(ly)}, 2.4f, velCol);
    DrawTxt("|v|", static_cast<int>(box.x + 28), static_cast<int>(box.y + 5), 11, velCol);

    DrawLineEx({box.x + 54, static_cast<float>(ly)}, {box.x + 61, static_cast<float>(ly)}, 1.8f, accCol);
    DrawLineEx({box.x + 65, static_cast<float>(ly)}, {box.x + 72, static_cast<float>(ly)}, 1.8f, accCol);
    DrawCircleLines(static_cast<int>(box.x + 63), ly, 3.0f, accCol);
    DrawTxt("|a|", static_cast<int>(box.x + 76), static_cast<int>(box.y + 5), 11, accCol);

    if (graph.size() < 2) return;

    float maxVal = 15.0f;
    for (const auto& s : graph) {
        maxVal = std::max(maxVal, std::max(s.speed, s.accel));
    }

    float innerTop = box.y + 22.0f;
    float innerH = box.height - 28.0f;
    float stepX = (box.width - 16.0f) / 160.0f;

    for (size_t i = 1; i < graph.size(); ++i) {
        float x0 = box.x + 8.0f + (i - 1) * stepX;
        float x1 = box.x + 8.0f + i * stepX;

        float vy0 = innerTop + innerH * (1.0f - graph[i - 1].speed / maxVal);
        float vy1 = innerTop + innerH * (1.0f - graph[i].speed / maxVal);
        DrawLineEx({x0, vy0}, {x1, vy1}, 2.4f, velCol);

        float ay0 = innerTop + innerH * (1.0f - graph[i - 1].accel / maxVal);
        float ay1 = innerTop + innerH * (1.0f - graph[i].accel / maxVal);
        if ((i / 3) % 2 == 0) {
            DrawLineEx({x0, ay0}, {x1, ay1}, 1.8f, accCol);
        }
        if (i % 14 == 0) {
            DrawCircleLines(static_cast<int>(x1), static_cast<int>(ay1), 3.0f, accCol);
        }
    }

    DrawTxt(TextFormat("max %.0f", maxVal), static_cast<int>(box.x + box.width - 48),
            static_cast<int>(box.y + 5), 11, Color{148, 163, 184, 255});
}
static void UpdateDrawFrame(void* arg) {
    PhysicsLab& lab = *static_cast<PhysicsLab*>(arg);

     UpdateViewportScale();
        if (IsKeyPressed(KEY_DELETE) || IsKeyPressed(KEY_BACKSPACE)) lab.DeleteSelectedBody();
        if (IsKeyPressed(KEY_SPACE)) lab.paused = !lab.paused;
        if (IsKeyPressed(KEY_R)) lab.LoadPreset(lab.mode);
        if (IsKeyPressed(KEY_N) && lab.paused) lab.StepPhysics(FIXED_DT);
        if (IsKeyPressed(KEY_ENTER) && lab.mode == LabMode::Projectile) lab.FireProjectile();

        // ---- Viewport Mouse Interaction ----
        Vector2 mouse = GetVirtualMouse();
        bool inViewport = (mouse.x >= 0 && mouse.x < VIEW_W && mouse.y > TOP_BAR_H &&
                           mouse.y < SCREEN_H - FLOOR_MARGIN_PX);

       if (inViewport && IsMouseButtonPressed(MOUSE_LEFT_BUTTON)) {
            Vec2 mw = ScreenToWorld(mouse);
            int hitIdx = -1;
            for (int i = static_cast<int>(lab.bodies.size()) - 1; i >= 0; --i) {
                if ((lab.bodies[i].pos - mw).Length() <= lab.bodies[i].radius + 0.30f) {
                    hitIdx = i;
                    break;
                }
            }
            if (hitIdx != -1) {
                lab.selectedIdx = hitIdx;
                lab.SyncSelectedProperties();
                lab.draggedIdx = hitIdx;
                lab.dragCurrentScreen = mouse;
                lab.bodies[hitIdx].vel = {0, 0};
                lab.bodies[hitIdx].omega = 0.0f;

                bool shiftHeld = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
                if (shiftHeld) {
                    // Shift + LMB: slingshot launch
                    lab.isDraggingBody = true;
                    lab.isMovingBody = false;
                } else {
                    // LMB: directly pick up and move the block/disc
                    lab.isMovingBody = true;
                    lab.isDraggingBody = false;
                    lab.moveGrabOffset = lab.bodies[hitIdx].pos - mw;
                }
            }
        }

        // Direct move: follow cursor while staying inside bounds and above the ramp
        if (lab.isMovingBody) {
            if (IsMouseButtonDown(MOUSE_LEFT_BUTTON) && lab.draggedIdx >= 0 &&
                lab.draggedIdx < static_cast<int>(lab.bodies.size())) {
                Body& b = lab.bodies[lab.draggedIdx];
                b.pos = ScreenToWorld(mouse) + lab.moveGrabOffset;
                b.vel = {0.0f, 0.0f};
                b.omega = 0.0f;
                b.trail.clear();

                // Snap cleanly onto the ramp surface instead of clipping inside it
                if (lab.rampEnabled) {
                    RampGeom ramp = lab.GetRamp();
                    Vec2 rel = b.pos - ramp.top;
                    float s = rel.Dot(ramp.tangent);
                    float d = rel.Dot(ramp.normal);
                    float sTransition = ramp.length - b.radius * std::tan(ramp.angleRad * 0.5f);

                    if (b.pos.x >= RAMP_X0 && s >= -0.05f && s <= sTransition && d < b.radius) {
                        b.pos += ramp.normal * (b.radius - d);
                        b.onRamp = true;
                        if (b.shape == ShapeType::Block) b.angle = ramp.angleRad;
                    } else {
                        if (b.pos.x < RAMP_X0 && b.pos.x + b.radius > RAMP_X0 &&
                            b.pos.y < ramp.top.y) {
                            b.pos.x = RAMP_X0 - b.radius;
                        }
                        b.onRamp = false;
                        if (b.shape == ShapeType::Block) b.angle = 0.0f;
                    }
                } else {
                    b.onRamp = false;
                }

                // Keep inside viewport walls and floor
                b.pos.x = std::clamp(b.pos.x, b.radius, WORLD_W - b.radius);
                b.pos.y = std::clamp(b.pos.y, b.radius, WORLD_H - b.radius - 0.1f);
                b.onGround = (!b.onRamp && b.pos.y <= b.radius + 0.01f);
            } else {
                lab.isMovingBody = false;
                lab.draggedIdx = -1;
            }
        }

        // Slingshot launch (Shift + LMB)
        if (lab.isDraggingBody) {
            lab.dragCurrentScreen = mouse;
            if (IsMouseButtonReleased(MOUSE_LEFT_BUTTON)) {
                if (lab.draggedIdx >= 0 && lab.draggedIdx < static_cast<int>(lab.bodies.size())) {
                    Body& b = lab.bodies[lab.draggedIdx];
                    Vec2 pull = b.pos - ScreenToWorld(lab.dragCurrentScreen);
                    if (pull.Length() > 0.2f) {
                        b.vel = pull * 3.2f;
                        b.trail.clear();
                    }
                }
                lab.isDraggingBody = false;
                lab.draggedIdx = -1;
            }
        }

        // Right-click spawns a new Disc or Block with the chosen mass
        if (inViewport && IsMouseButtonPressed(MOUSE_RIGHT_BUTTON)) {
            Body b;
            b.shape = lab.defaultShape;
            b.name = (b.shape == ShapeType::Disc ? "Disc #" : "Block #") +
                     std::to_string(lab.bodies.size() + 1);
            b.pos = ScreenToWorld(mouse);
            b.mass = lab.spawnMass;
            b.radius = MassToRadius(lab.spawnMass);
            b.restitution = lab.restitution;
            b.color = ColorFromHSV(static_cast<float>((lab.bodies.size() * 67) % 360), 0.72f, 0.92f);
            lab.bodies.push_back(b);
            lab.selectedIdx = static_cast<int>(lab.bodies.size()) - 1;
        }

        // ---- Fixed-Timestep Simulation Advance ----
        if (!lab.paused) {
            float frameDt = std::min(GetFrameTime(), 0.05f) * lab.timeScale;
            lab.accumulator += frameDt;
            while (lab.accumulator >= FIXED_DT) {
                lab.StepPhysics(FIXED_DT);
                lab.accumulator -= FIXED_DT;
            }
        }

        // ====================================================================
        // RENDERING
        // ====================================================================
        BeginDrawing();
ClearBackground(Color{15, 23, 42, 255});

Camera2D viewCam = {0};
viewCam.offset = {gOffsetX, gOffsetY};
viewCam.target = {0.0f, 0.0f};
viewCam.zoom = gScale;
BeginMode2D(viewCam);

        // 1. Simulation Viewport
        DrawBlueprintGrid();
        DrawInclinedRamp(lab);
        DrawProjectilePreview(lab);
        DrawCollisionsSummary(lab);

        // Trails & Bodies
        for (int i = 0; i < static_cast<int>(lab.bodies.size()); ++i) {
            const Body& b = lab.bodies[i];
            if (lab.showTrails && b.trail.size() > 1) {
                for (size_t t = 1; t < b.trail.size(); ++t) {
                    float alpha = static_cast<float>(t) / static_cast<float>(b.trail.size());
                    DrawLineEx(WorldToScreen(b.trail[t - 1]), WorldToScreen(b.trail[t]), 2.0f,
                               ColorAlpha(b.color, alpha * 0.55f));
                }
            }

            Vector2 sp = WorldToScreen(b.pos);
            float rPx = b.radius * PIXELS_PER_METER;

            if (b.shape == ShapeType::Disc) {
                DrawCircleV(sp, rPx, b.color);
                // Rotating spoke so students clearly see rolling vs sliding
                Vector2 rim = {sp.x + std::cos(b.angle) * (rPx - 2.0f),
                               sp.y + std::sin(b.angle) * (rPx - 2.0f)};
                DrawLineEx(sp, rim, 2.5f, Color{15, 23, 42, 210});
                DrawCircleV(sp, 3.0f, Color{15, 23, 42, 220});

                DrawCircleLines(static_cast<int>(sp.x), static_cast<int>(sp.y), rPx,
                                (i == lab.selectedIdx) ? WHITE : Color{15, 23, 42, 220});
                if (i == lab.selectedIdx) {
                    DrawCircleLines(static_cast<int>(sp.x), static_cast<int>(sp.y), rPx + 4.0f,
                                    Color{250, 204, 21, 230});
                }
            } else {
                float wPx = rPx * 2.5f;
                float hPx = rPx * 2.0f;
                float deg = b.angle * 180.0f / PI_F;
                DrawRectanglePro({sp.x, sp.y, wPx, hPx}, {wPx * 0.5f, hPx * 0.5f}, deg, b.color);
                DrawRotatedRectOutline(sp, wPx, hPx, b.angle, 1.8f,
                                       (i == lab.selectedIdx) ? WHITE : Color{15, 23, 42, 220});
                if (i == lab.selectedIdx) {
                    DrawRotatedRectOutline(sp, wPx + 8.0f, hPx + 8.0f, b.angle, 1.6f,
                                           Color{250, 204, 21, 230});
                }
            }

            // Mass label
            const char* mLabel = TextFormat("%.1fkg", b.mass);
            int lw = MeasureTxt(mLabel, 12);
            DrawTxt(mLabel, static_cast<int>(sp.x - lw * 0.5f), static_cast<int>(sp.y - 6), 12,
                     Color{15, 23, 42, 255});

            // Free Body Diagram & Kinematics Vectors
            if (lab.showFBD) {
    DrawVectorArrow(sp, b.fGravity,  2.0f, Color{255, 90, 95, 235},   "Fg",   VecStyle::FBD);      // Coral Red
    DrawVectorArrow(sp, b.fNormal,   2.0f, Color{192, 132, 252, 235}, "N",    VecStyle::FBD);      // Violet
    DrawVectorArrow(sp, b.fFriction, 2.0f, Color{255, 159, 28, 240},  "f",    VecStyle::FBD);      // Tangerine
    DrawVectorArrow(sp, b.fDrag,     2.0f, Color{148, 210, 189, 235}, "Fd",   VecStyle::FBD);      // Mint
    DrawVectorArrow(sp, b.fApplied,  2.0f, Color{46, 204, 113, 245},  "Fapp", VecStyle::FBD);      // Emerald
}
if (lab.showNetForce) {
    DrawVectorArrow(sp, b.fNet, 2.0f, Color{255, 45, 117, 255}, "Fnet", VecStyle::NetForce);       // Hot Magenta
}
if (lab.showVel) {
    DrawVectorArrow(sp, b.vel, 10.0f, Color{0, 212, 255, 255}, "v", VecStyle::Velocity);           // Electric Cyan
}
if (lab.showAcc) {
    DrawVectorArrow(sp, b.acc, 7.0f, Color{255, 214, 10, 255}, "a", VecStyle::Accel);              // Vivid Gold
}
        }

        // Slingshot guide
        if (lab.isDraggingBody && lab.draggedIdx >= 0 &&
            lab.draggedIdx < static_cast<int>(lab.bodies.size())) {
            const Body& b = lab.bodies[lab.draggedIdx];
            Vector2 sp = WorldToScreen(b.pos);
            Vec2 launchV = (b.pos - ScreenToWorld(lab.dragCurrentScreen)) * 3.2f;
            DrawLineEx(sp, lab.dragCurrentScreen, 2.0f, Color{255, 255, 255, 130});
            DrawVectorArrow(sp, launchV, 10.0f, Color{52, 211, 153, 255},
                            TextFormat("v0 = %.1f m/s", launchV.Length()));
        }

        DrawTxt("LMB Drag: Move  |  Shift+LMB: Slingshot  |  RMB: Spawn  |  A/D/W: Push  |  SPACE: Pause",
                 14, SCREEN_H - 22, 12, Color{148, 163, 184, 255});

        // 2. Top Navigation Bar
        DrawRectangle(0, 0, SCREEN_W, TOP_BAR_H, Color{15, 23, 42, 255});
        DrawLine(0, TOP_BAR_H, SCREEN_W, TOP_BAR_H, Color{51, 65, 85, 255});
        DrawTxt("Labsics 2D", 14, 16, 20, Color{56, 189, 248, 255});

        if (UiButton({164, 10, 94, 32}, "1.Free Fall", lab.mode == LabMode::FreeFall))
            lab.LoadPreset(LabMode::FreeFall);
        if (UiButton({264, 10, 100, 32}, "2.Projectile", lab.mode == LabMode::Projectile))
            lab.LoadPreset(LabMode::Projectile);
        if (UiButton({370, 10, 86, 32}, "3.Forces", lab.mode == LabMode::ForcesFriction))
            lab.LoadPreset(LabMode::ForcesFriction);
        if (UiButton({462, 10, 82, 32}, "4.Ramp", lab.mode == LabMode::InclinedRamp))
            lab.LoadPreset(LabMode::InclinedRamp);
        if (UiButton({550, 10, 100, 32}, "5.Collisions", lab.mode == LabMode::Collisions))
            lab.LoadPreset(LabMode::Collisions);

        if (UiButton({672, 10, 74, 32}, lab.paused ? "PLAY" : "PAUSE", !lab.paused,
                     Color{16, 185, 129, 255}))
            lab.paused = !lab.paused;
        if (UiButton({752, 10, 58, 32}, "STEP")) {
            lab.paused = true;
            lab.StepPhysics(FIXED_DT);
        }
        if (UiButton({816, 10, 64, 32}, "RESET")) lab.LoadPreset(lab.mode);

        if (UiButton({896, 10, 50, 32}, "0.25x", lab.timeScale < 0.3f)) lab.timeScale = 0.25f;
        if (UiButton({952, 10, 44, 32}, "0.5x", lab.timeScale > 0.4f && lab.timeScale < 0.7f))
            lab.timeScale = 0.5f;
        if (UiButton({1002, 10, 44, 32}, "1.0x", lab.timeScale > 0.9f)) lab.timeScale = 1.0f;

        DrawTxt(TextFormat("t = %.1fs", lab.simTime), 1064, 18, 15, Color{203, 213, 225, 255});

        // 3. Right Inspector Panel
        float px = static_cast<float>(VIEW_W);
        float pw = PANEL_W - 28.0f;
        DrawRectangle(VIEW_W, TOP_BAR_H, PANEL_W, VIEW_H, Color{15, 23, 42, 255});
        DrawLine(VIEW_W, TOP_BAR_H, VIEW_W, SCREEN_H, Color{51, 65, 85, 255});

        float y = TOP_BAR_H + 10.0f;

        // Live Telemetry & Formula in Action
        if (lab.selectedIdx >= 0 && lab.selectedIdx < static_cast<int>(lab.bodies.size())) {
            const Body& sb = lab.bodies[lab.selectedIdx];
            float speed = sb.vel.Length();
            float accel = sb.acc.Length();
            float ke = 0.5f * sb.mass * speed * speed +
                       (sb.shape == ShapeType::Disc
                            ? 0.25f * sb.mass * sb.radius * sb.radius * sb.omega * sb.omega
                            : 0.0f);
            float pe = sb.mass * lab.gravity * std::max(0.0f, sb.pos.y - sb.radius);

            DrawTxt(TextFormat("INSPECTING: %s (%s)", sb.name.c_str(),
                                sb.shape == ShapeType::Disc ? "Disc" : "Block"),
                     static_cast<int>(px + 14), static_cast<int>(y), 13, sb.color);
            y += 18.0f;

            DrawRectangleRec({px + 14, y, pw, 104}, Color{22, 32, 51, 255});
            DrawRectangleLinesEx({px + 14, y, pw, 104}, 1.0f, Color{51, 65, 85, 255});
            DrawTxt(TextFormat("Pos: (%.2f, %.2f) m   |   Mass: %.1f kg", sb.pos.x, sb.pos.y,
                                sb.mass),
                     static_cast<int>(px + 22), static_cast<int>(y + 7), 12, RAYWHITE);
            DrawTxt(TextFormat("Vel: (%.2f, %.2f)   |v| = %.2f m/s", sb.vel.x, sb.vel.y, speed),
                     static_cast<int>(px + 22), static_cast<int>(y + 25), 12,
                     Color{56, 189, 248, 255});
            DrawTxt(TextFormat("Acc: (%.2f, %.2f)   |a| = %.2f m/s^2", sb.acc.x, sb.acc.y, accel),
                     static_cast<int>(px + 22), static_cast<int>(y + 43), 12,
                     Color{250, 204, 21, 255});
            DrawTxt(TextFormat("KE: %.1f J  |  PE: %.1f J  |  Total: %.1f J", ke, pe, ke + pe),
                     static_cast<int>(px + 22), static_cast<int>(y + 61), 12,
                     Color{167, 243, 208, 255});
            DrawLine(static_cast<int>(px + 22), static_cast<int>(y + 78),
                     static_cast<int>(px + PANEL_W - 22), static_cast<int>(y + 78),
                     Color{51, 65, 85, 255});
            DrawTxt(TextFormat("F = m*a : %.1f N = %.1f kg * %.2f m/s^2", sb.fNet.Length(),
                                sb.mass, accel),
                     static_cast<int>(px + 22), static_cast<int>(y + 84), 12,
                     Color{251, 113, 133, 255});
            y += 114.0f;
        }

        // ---- OBJECT SHAPE & MASS ----
        DrawTxt("OBJECT SHAPE & MASS", static_cast<int>(px + 14), static_cast<int>(y), 11,
                 Color{148, 163, 184, 255});
        y += 16.0f;

        float halfW = (pw - 8.0f) * 0.5f;
        bool isDisc = (lab.defaultShape == ShapeType::Disc);
        if (UiButton({px + 14, y, halfW, 26}, "Circular Disc", isDisc, Color{14, 116, 144, 255})) {
            lab.defaultShape = ShapeType::Disc;
            if (lab.selectedIdx >= 0 && lab.selectedIdx < static_cast<int>(lab.bodies.size())) {
                Body& sb = lab.bodies[lab.selectedIdx];
                sb.shape = ShapeType::Disc;
                sb.omega = 0.0f;
                sb.angle = 0.0f;
            }
        }
        if (UiButton({px + 14 + halfW + 8, y, halfW, 26}, "Rectangular Block", !isDisc,
                     Color{5, 150, 105, 255})) {
            lab.defaultShape = ShapeType::Block;
            if (lab.selectedIdx >= 0 && lab.selectedIdx < static_cast<int>(lab.bodies.size())) {
                Body& sb = lab.bodies[lab.selectedIdx];
                sb.shape = ShapeType::Block;
                sb.omega = 0.0f;
                sb.angle = sb.onRamp ? lab.GetRamp().angleRad : 0.0f;
            }
        }
        y += 46.0f;

        if (UiSlider(1, {px + 14, y, pw, 8}, "Object Mass (m)", &lab.spawnMass, 0.5f, 25.0f, "kg",
                     "%.1f %s")) {
            if (lab.selectedIdx >= 0 && lab.selectedIdx < static_cast<int>(lab.bodies.size())) {
                Body& sb = lab.bodies[lab.selectedIdx];
                float oldR = sb.radius;
                sb.mass = lab.spawnMass;
                sb.radius = MassToRadius(sb.mass);
                float dr = sb.radius - oldR;
                if (sb.onRamp) {
                    sb.pos += lab.GetRamp().normal * dr;
                } else if (sb.onGround) {
                    sb.pos.y = sb.radius;
                }
            }
        }
        y += 22.0f;
       // ---- SPAWN CUSTOM COUNT (DISCS OR BLOCKS) ----
        // ---- SPAWN CUSTOM COUNT & DELETE ----
        float sx = px + 14.0f;
        if (UiButton({sx, y, 24, 26}, "-", false, Color{37, 99, 235, 255}, 14)) {
            lab.spawnCount = std::max(1, lab.spawnCount - 1);
        }
        const char* qtyText = TextFormat("x%d", lab.spawnCount);
        int qw = MeasureTxt(qtyText, 13);
        DrawTxt(qtyText, static_cast<int>(sx + 24 + (32 - qw) * 0.5f),
                 static_cast<int>(y + 6), 13, RAYWHITE);
        if (UiButton({sx + 56, y, 24, 26}, "+", false, Color{37, 99, 235, 255}, 14)) {
            lab.spawnCount = std::min(20, lab.spawnCount + 1);
        }
        if (UiButton({sx + 86, y, 60, 26}, "+Disc", false, Color{14, 116, 144, 255}, 12)) {
            lab.SpawnCustomBodies(lab.spawnCount, ShapeType::Disc);
        }
        if (UiButton({sx + 150, y, 66, 26}, "+Block", false, Color{5, 150, 105, 255}, 12)) {
            lab.SpawnCustomBodies(lab.spawnCount, ShapeType::Block);
        }
        if (UiButton({sx + 222, y, 56, 26}, "Del", false, Color{185, 28, 28, 255}, 12)) {
            lab.DeleteSelectedBody();
        }
        if (UiButton({sx + 282, y, 58, 26}, "Clear", false, Color{153, 27, 27, 255}, 12)) {
            lab.bodies.clear();
            lab.selectedIdx = -1;
            lab.isMovingBody = false;
            lab.isDraggingBody = false;
            lab.draggedIdx = -1;
            lab.ClearTelemetry();
        }
        y += 34.0f;
        // ---- INCLINED RAMP CONTROLS ----
        DrawTxt("INCLINED RAMP", static_cast<int>(px + 14), static_cast<int>(y), 11,
                 Color{148, 163, 184, 255});
        y += 16.0f;

        float thirdW = (pw - 12.0f) / 3.0f;
        if (UiToggle({px + 14, y, thirdW, 26}, "Ramp", &lab.rampEnabled, Color{250, 204, 21, 255})) {
            if (lab.rampEnabled && lab.selectedIdx >= 0 &&
                lab.selectedIdx < static_cast<int>(lab.bodies.size())) {
                lab.PlaceBodyOnRamp(lab.bodies[lab.selectedIdx], 1.4f);
            }
        }
        if (UiButton({px + 14 + thirdW + 6, y, thirdW, 26}, "On Ramp", false,
                     Color{37, 99, 235, 255}, 12)) {
            lab.rampEnabled = true;
            if (lab.selectedIdx >= 0 && lab.selectedIdx < static_cast<int>(lab.bodies.size())) {
                lab.PlaceBodyOnRamp(lab.bodies[lab.selectedIdx], 1.4f);
            }
        }
        if (UiButton({px + 14 + (thirdW + 6) * 2, y, thirdW, 26}, "Disc vs Blk", false,
                     Color{217, 119, 6, 255}, 12)) {
            lab.SetupDiscVsBlockRace();
        }
        y += 46.0f;

        float prevAngle = lab.rampAngleDeg;
        if (UiSlider(2, {px + 14, y, pw, 8}, "Ramp Angle (theta)", &lab.rampAngleDeg, 0.0f, 90.0f,
                     "deg", "%.1f %s")) {
            lab.rampEnabled = true;
            // Re-seat bodies resting on the ramp so tilting feels smooth
            RampGeom oldR = lab.GetRamp();
            // Compute previous s along old ramp using old angle
            float oldRad = prevAngle * PI_F / 180.0f;
            float maxLenX = (WORLD_W - RAMP_X0 - 3.0f) / std::max(0.10f, std::cos(oldRad));
            float maxLenY = (WORLD_H - 2.2f) / std::max(0.08f, std::sin(oldRad));
            float oldLen = std::min({12.0f, maxLenX, maxLenY});
            Vec2 oldTop = {RAMP_X0, oldLen * std::sin(oldRad)};
            Vec2 oldTang = {std::cos(oldRad), -std::sin(oldRad)};
            (void)oldR;

            for (auto& b : lab.bodies) {
                if (b.onRamp) {
                    float s = (b.pos - oldTop).Dot(oldTang);
                    lab.PlaceBodyOnRamp(b, s);
                }
            }
        }
        y += 22.0f;

        // ---- ENVIRONMENT & FORCES ----
        DrawTxt("ENVIRONMENT & FORCES", static_cast<int>(px + 14), static_cast<int>(y), 11,
                 Color{148, 163, 184, 255});
        y += 28.0f;

        UiSlider(3, {px + 14, y, pw, 8}, "Gravity (g)", &lab.gravity, 0.0f, 20.0f, "m/s^2");
        y += 14.0f;
        if (UiButton({px + 14, y, thirdW, 22}, "Earth 9.81", std::fabs(lab.gravity - 9.81f) < 0.1f,
                     Color{37, 99, 235, 255}, 12))
            lab.gravity = 9.81f;
        if (UiButton({px + 14 + thirdW + 6, y, thirdW, 22}, "Moon 1.62",
                     std::fabs(lab.gravity - 1.62f) < 0.1f, Color{37, 99, 235, 255}, 12))
            lab.gravity = 1.62f;
        if (UiButton({px + 14 + (thirdW + 6) * 2, y, thirdW, 22}, "Zero-G 0.0", lab.gravity < 0.05f,
                     Color{37, 99, 235, 255}, 12))
            lab.gravity = 0.0f;
        y += 44.0f;

        // Compact 2-column sliders
        UiSlider(4, {px + 14, y, halfW, 8}, "Friction (mu_k)", &lab.frictionMu, 0.0f, 0.9f, "");
        UiSlider(5, {px + 14 + halfW + 8, y, halfW, 8}, "Bounce (e)", &lab.restitution, 0.0f, 1.0f,
                 "");
        y += 32.0f;

        if (lab.mode == LabMode::Projectile) {
            UiSlider(6, {px + 14, y, halfW, 8}, "Launch v0", &lab.launchSpeed, 4.0f, 22.0f, "m/s",
                     "%.1f %s");
            UiSlider(7, {px + 14 + halfW + 8, y, halfW, 8}, "Angle", &lab.launchAngleDeg, 5.0f,
                     85.0f, "deg", "%.0f %s");
            y += 16.0f;
            if (UiButton({px + 14, y, pw, 26}, "FIRE PROJECTILE (ENTER)", true,
                         Color{217, 119, 6, 255}))
                lab.FireProjectile();
            y += 34.0f;
        } else {
            UiSlider(8, {px + 14, y, halfW, 8}, "Air Drag", &lab.airDragCoeff, 0.0f, 0.6f, "kg/m");
            UiSlider(9, {px + 14 + halfW + 8, y, halfW, 8}, "Push Force", &lab.appliedForce, -60.0f,
                     60.0f, "N", "%.0f %s");
            y += 22.0f;
        }

        // ---- VECTOR OVERLAYS ----
        DrawTxt("VECTOR OVERLAYS", static_cast<int>(px + 14), static_cast<int>(y), 11,
                 Color{148, 163, 184, 255});
        y += 15.0f;

        UiToggle({px + 14, y, thirdW, 24}, "v (cyan)", &lab.showVel, Color{0, 212, 255, 255});
UiToggle({px + 14 + thirdW + 6, y, thirdW, 24}, "a (gold)", &lab.showAcc, Color{255, 214, 10, 255});
UiToggle({px + 14 + (thirdW + 6) * 2, y, thirdW, 24}, "Fnet (pink)", &lab.showNetForce, Color{255, 45, 117, 255});
        y += 28.0f;

        UiToggle({px + 14, y, halfW, 24}, "Free Body Forces", &lab.showFBD,
                 Color{52, 211, 153, 255});
        UiToggle({px + 14 + halfW + 8, y, halfW, 24}, "Motion Trails", &lab.showTrails,
                 Color{192, 132, 252, 255});
        y += 32.0f;

        // ---- LIVE TELEMETRY GRAPH ----
        float graphH = std::max(76.0f, static_cast<float>(SCREEN_H) - y - 12.0f);
        DrawTelemetryGraph({px + 14, y, pw, graphH}, lab.graph);

        EndMode2D();
        EndDrawing();
}
// ============================================================================
// Main Application Loop
// ============================================================================
int main() {
    SetConfigFlags(FLAG_MSAA_4X_HINT|FLAG_WINDOW_RESIZABLE|FLAG_WINDOW_HIGHDPI);
    InitWindow(SCREEN_W, SCREEN_H, "Labsics 2D - High School Physics Engine (C++ / raylib)");
    gFont = GetFontDefault();
#if defined(__EMSCRIPTEN__)
    std::string fontPath = "assets/Oswald-VariableFont_wght.ttf";
#else
    const char* home = std::getenv("HOME");
    std::string fontPath = home
        ? (std::string(home) + "/.local/share/fonts/Oswald-VariableFont_wght.ttf")
        : "";
#endif

    if (!fontPath.empty() && FileExists(fontPath.c_str())) {
        gFont = LoadFontEx(fontPath.c_str(), 48, nullptr, 0);
#if defined(__EMSCRIPTEN__)
        SetTextureFilter(gFont.texture, TEXTURE_FILTER_BILINEAR);
#else
        GenTextureMipmaps(&gFont.texture);
        SetTextureFilter(gFont.texture, TEXTURE_FILTER_TRILINEAR);
#endif
        gCustomFontLoaded = true;
    }
    /*home = std::getenv("HOME");
    std::string fontPath = home ? (std::string(home) + "/.local/share/fonts/Oswald-VariableFont_wght.ttf") : "";*/

    if (!fontPath.empty() && FileExists(fontPath.c_str())) {
        gFont = LoadFontEx(fontPath.c_str(), 64, nullptr, 0);
        SetTextureFilter(gFont.texture, TEXTURE_FILTER_BILINEAR);
        gCustomFontLoaded = true;
    }
    SetWindowMinSize(640,400);
    SetTargetFPS(60);
   /*RenderTexture2D target = LoadRenderTexture(SCREEN_W, SCREEN_H);
   SetTextureFilter(target.texture, TEXTURE_FILTER_BILINEAR);*/
  /* const char* bwFrag =
   	"#version 330\n"
   	"in vec2 fragTexCoord;\n"
   	"in vec4 fragColor;\n"
   	"uniform sampler2D texture0;\n"
   	"out vec4 finalColor;\n"
   	"void main(){\n"
   	"    vec4 c = texture(texture0, fragTexCoord) * fragColor;\n"
    "    float g = dot(c.rgb, vec3(0.299, 0.587, 0.114));\n"
    "    g = smoothstep(0.08, 0.90, g);\n" 
    //"    g=1.0-g;\n"
    "    finalColor = vec4(vec3(g), c.a);\n"
    "}\n";
Shader bwShader = LoadShaderFromMemory(nullptr, bwFrag);*/
    PhysicsLab lab;
    lab.LoadPreset(LabMode::InclinedRamp);

    #if defined(__EMSCRIPTEN__)
    emscripten_set_main_loop_arg(UpdateDrawFrame, &lab, 0, 1);
#else
    SetTargetFPS(60);
    while (!WindowShouldClose()) {
        UpdateDrawFrame(&lab);
    }
    // Keep your existing UnloadFont lines here:
    if (gCustomFontLoaded) UnloadFont(gFont);
    CloseWindow();
#endif
    return 0;
}
