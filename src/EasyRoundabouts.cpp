#include <windows.h>
#include <d3d11.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <cwchar>
#include <string>
#include <unordered_set>
#include <vector>

#include "tesmio_api.h"

namespace {
constexpr size_t roadToolRva = 0x3ef150;
constexpr size_t railToolRva = 0x3f3790;
constexpr size_t footpathToolRva = 0x3f5910;
constexpr size_t maxArcSpans = 400;
constexpr size_t buildRouteRva = 0x5230e0;
constexpr size_t validateRouteRva = 0x543770;
constexpr size_t startRouteRva = 0x522630;
constexpr size_t commitRouteRva = 0x53f070;
constexpr size_t resetPreviewRva = 0x568ef0;
constexpr size_t removeEdgeRva = 0x569980;
constexpr size_t splitEdgeRva = 0x56abb0;
constexpr size_t rebuildEdgeRva = 0x578570;
constexpr size_t refreshNodeRva = 0x5680b0;
constexpr size_t mouseHeldRva = 0xa9ef50;
constexpr size_t mousePressedRva = 0xa9ef51;
constexpr size_t worldPointerRva = 0x9ddc88;
constexpr size_t debugDrawContextRva = 0xa34d90;
constexpr size_t roadPlannerOffset = 0xf840;
constexpr size_t railPlannerOffset = 0xf9a8;
constexpr size_t footpathPlannerOffset = 0xfa08;
constexpr size_t parallelModeOffset = 0xf6a0;
constexpr size_t dragOffset = 0xd34c;
constexpr size_t cursorOffset = 0xf9c;
constexpr size_t validOffset = 0x315;
constexpr size_t startNodeOffset = 0x428;
constexpr size_t endNodeOffset = 0x430;
constexpr size_t endAttachmentNodeOffset = 0x740;
constexpr size_t startAttachedOffset = 0x748;
constexpr size_t endAttachedOffset = 0x749;
constexpr size_t edgesOffset = 0x2b0;
constexpr size_t edgeStartOffset = 0x20;
constexpr size_t edgeEndOffset = 0x28;
constexpr size_t terrainOffset = 0xf78;
constexpr size_t buildingsOffset = 0x1098;

constexpr unsigned char roadToolBytes[] = {
    0x48, 0x89, 0x5c, 0x24, 0x08, 0x48, 0x89, 0x7c, 0x24, 0x10,
    0x55, 0x48, 0x8b, 0xec, 0x48, 0x83, 0xec, 0x70
};
constexpr unsigned char railToolBytes[] = {
    0x48, 0x89, 0x5c, 0x24, 0x08, 0x55, 0x48, 0x8b, 0xec, 0x48, 0x83, 0xec, 0x70,
    0x80, 0xb9, 0xec, 0x0f, 0x00, 0x00, 0x00
};
constexpr unsigned char buildRouteBytes[] = {
    0x40, 0x55, 0x53, 0x56, 0x57, 0x41, 0x54, 0x41, 0x55, 0x41,
    0x56, 0x41, 0x57, 0x48, 0x8d, 0xac, 0x24, 0xc8, 0xc3, 0xff, 0xff
};
constexpr unsigned char validateRouteBytes[] = {
    0x48, 0x8b, 0xc4, 0x88, 0x50, 0x10, 0x55, 0x53, 0x56, 0x57,
    0x41, 0x54, 0x41, 0x55
};
constexpr unsigned char startRouteBytes[] = {0x48, 0x89, 0x5c, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24, 0x10};
constexpr unsigned char commitRouteBytes[] = {0x48, 0x8b, 0xc4, 0x55, 0x41, 0x54, 0x41, 0x55, 0x41, 0x56};
constexpr unsigned char resetPreviewBytes[] = {0x40, 0x56, 0x41, 0x54, 0x41, 0x57, 0x48, 0x83, 0xec, 0x20};
constexpr unsigned char removeEdgeBytes[] = {0x48, 0x8b, 0xc4, 0x55, 0x56, 0x57, 0x41, 0x54, 0x41, 0x55};
constexpr unsigned char splitEdgeBytes[] = {0x48, 0x8b, 0xc4, 0x44, 0x89, 0x40, 0x18, 0x48, 0x89, 0x48, 0x08};
constexpr unsigned char rebuildEdgeBytes[] = {0x40, 0x55, 0x53, 0x56, 0x57, 0x48, 0x8d, 0xac, 0x24, 0xf8, 0x9c, 0xff, 0xff};
constexpr unsigned char refreshNodeBytes[] = {0x48, 0x8b, 0xc4, 0x48, 0x89, 0x48, 0x08, 0x55, 0x41, 0x55};

struct Point { float x, y, z; };
struct LabelBasis { Point right{1,0,0}; Point up{0,0,1}; };
struct Sample { Point position, tangent; };
static_assert(sizeof(Sample) == 24);
struct SampleList { const Sample* begin; const Sample* end; const Sample* capacity; };

using RoadTool = void (*)(unsigned char*, int, int);
using BuildRoute = uintptr_t (*)(unsigned char*, const Point*, int, int,
                                uint8_t, uint8_t, uint8_t, const SampleList*, uint8_t, uint8_t);
using ValidateRoute = void (*)(unsigned char*, uint8_t);
using StartRoute = void (*)(unsigned char*, const Point*, uintptr_t, uint8_t, int, const unsigned char*, const Point*);
using CommitRoute = void (*)(unsigned char*, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t);
using ResetPreview = void (*)(unsigned char*, unsigned char*);
using RemoveEdge = void (*)(unsigned char*, unsigned char*, uint8_t, int, uint8_t);
using SplitEdge = void (*)(unsigned char*, int, int, unsigned char*);
using RebuildEdge = void (*)(unsigned char*, unsigned char*, uint8_t, uint8_t, void*);
using RefreshNode = void (*)(unsigned char*, unsigned char*);
using RenderCamera = void* (*)(void*);
using CameraVector = Point* (*)(void*, Point*);
using BuildingTypeCount = unsigned (*)(void*);
using BuildingFragmentCount = int (*)(void*, int);
using BuildingType = unsigned char* (*)(void*, int);
using BuildingFragment = unsigned char* (*)(void*, int, int);
using DrawLine = void (*)(void*, const Point*, const Point*, uint32_t, void*);
struct Point2 { float x, y; };
using TerrainSize = Point2* (*)(void*, Point2*);
using TerrainResolution = int (*)(void*);
using TerrainHeight = float (*)(void*, const Point*);
using InputAxis = float (*)(void*, char*, int*, float, float);
using RefreshInput = void (*)(void*, HWND, void*);
using InputButton = bool (*)(void*, char*);
using EndPanelDraw = void (*)(void*);

const TsmHost* host = nullptr;
RoadTool nativeRoadTool = nullptr;
RoadTool nativeRailTool = nullptr;
RoadTool nativeFootpathTool = nullptr;
BuildRoute nativeBuildRoute = nullptr;
ValidateRoute nativeValidateRoute = nullptr;
StartRoute nativeStartRoute = nullptr;
CommitRoute nativeCommitRoute = nullptr;
ResetPreview nativeResetPreview = nullptr;
RemoveEdge nativeRemoveEdge = nullptr;
SplitEdge nativeSplitEdge = nullptr;
RebuildEdge nativeRebuildEdge = nullptr;
RefreshNode nativeRefreshNode = nullptr;
DrawLine nativeDrawLine = nullptr;
RenderCamera renderCamera = nullptr;
CameraVector cameraPosition = nullptr;
CameraVector cameraLookAt = nullptr;
CameraVector cameraUp = nullptr;
BuildingTypeCount buildingTypeCount = nullptr;
BuildingFragmentCount buildingFragmentCount = nullptr;
BuildingType buildingType = nullptr;
BuildingFragment buildingFragment = nullptr;
TerrainHeight terrainHeight = nullptr;
TerrainSize terrainSize = nullptr;
TerrainResolution terrainResolution = nullptr;
InputAxis nativeInputAxis = nullptr;
RefreshInput previousRefresh = nullptr;
InputButton nativeButtonDown = nullptr;
InputButton nativeButtonPress = nullptr;
EndPanelDraw nativeEndPanelDraw = nullptr;
ID3D11DeviceContext** previewContextSlot = nullptr;
ID3D11RenderTargetView** previewBackbufferSlot = nullptr;
void** axisSlot = nullptr;

enum class Network { Road, Rail, Footpath };

struct ToolState {
    Network network = Network::Road;
    bool enabled = false;
    bool pressHandled = false;
    bool swallowRelease = false;
    float radius = 35.0f;
    int radiusTick = 20;
    float gridCell = 0;
    float wheelSteps = 0;
    unsigned char* planner = nullptr;
    unsigned char* controller = nullptr;
    ULONGLONG updated = 0;
};
thread_local ToolState state;
thread_local int roadRadiusTicks = 20;
thread_local int railRadiusTicks = 75;
thread_local int footpathRadiusTicks = 10;

int& rememberedRadius(Network network) {
    if (network == Network::Rail) return railRadiusTicks;
    if (network == Network::Footpath) return footpathRadiusTicks;
    return roadRadiusTicks;
}

// Parallel Footpaths reads the native F4 flag inside its route and input hooks.
// Suppress it only for our calls, preserving the user's setting on every exit.
struct ScopedParallelPause {
    unsigned char* flag = nullptr;
    unsigned char saved = 0;
    explicit ScopedParallelPause(unsigned char* controller) {
        if (controller && host->readablePtr(controller + parallelModeOffset, 1)) {
            flag = controller + parallelModeOffset;
            saved = *flag;
            *flag = 0;
        }
    }
    ~ScopedParallelPause() { if (flag) *flag = saved; }
    ScopedParallelPause(const ScopedParallelPause&) = delete;
    ScopedParallelPause& operator=(const ScopedParallelPause&) = delete;
};

struct ActivationBinding {
    unsigned modifiers = 1;
    int key = 'R';
};
ActivationBinding activation;
char activationText[96] = "ALT+R";

bool parseActivation(const char* text, ActivationBinding& result) {
    if (!text || std::strlen(text) >= sizeof(activationText)) return false;
    std::string compact;
    for (const auto* p = text; *p; ++p) {
        const auto ch = static_cast<unsigned char>(*p);
        if (!std::isspace(ch)) compact.push_back(static_cast<char>(std::toupper(ch)));
    }
    ActivationBinding parsed{0, 0};
    if (compact == "NONE") { result = parsed; return true; }
    size_t from = 0;
    while (from < compact.size()) {
        const auto plus = compact.find('+', from);
        const auto token = compact.substr(from, plus == std::string::npos ? plus : plus - from);
        unsigned modifier = 0;
        if (token == "ALT") modifier = 1;
        else if (token == "CTRL" || token == "CONTROL") modifier = 2;
        else if (token == "SHIFT") modifier = 4;
        if (modifier) {
            if (parsed.modifiers & modifier) return false;
            parsed.modifiers |= modifier;
        } else {
            if (parsed.key || token.empty()) return false;
            if (token.size() == 1 && ((token[0] >= 'A' && token[0] <= 'Z') || (token[0] >= '0' && token[0] <= '9')))
                parsed.key = token[0];
            else if (token == "SPACE") parsed.key = VK_SPACE;
            else if (token[0] == 'F' && token.size() <= 3) {
                unsigned number = 0;
                for (size_t i = 1; i < token.size(); ++i) {
                    if (token[i] < '0' || token[i] > '9') return false;
                    number = number * 10 + static_cast<unsigned>(token[i] - '0');
                }
                if (number < 1 || number > 24) return false;
                parsed.key = VK_F1 + static_cast<int>(number) - 1;
            } else return false;
        }
        if (plus == std::string::npos) break;
        from = plus + 1;
        if (from == compact.size()) return false;
    }
    if (!parsed.modifiers && !parsed.key) return false;
    result = parsed;
    return true;
}

template<class T> T read(const unsigned char* ptr, size_t offset) {
    T value;
    std::memcpy(&value, ptr + offset, sizeof(value));
    return value;
}

bool keyDown(int key) { return (GetAsyncKeyState(key) & 0x8000) != 0; }

bool activationDown() {
    if (!activation.modifiers && !activation.key) return false;
    return (!(activation.modifiers & 1) || keyDown(VK_MENU)) &&
           (!(activation.modifiers & 2) || keyDown(VK_CONTROL)) &&
           (!(activation.modifiers & 4) || keyDown(VK_SHIFT)) &&
           (!activation.key || keyDown(activation.key));
}

bool ownsCameraInput() {
    return state.planner && GetTickCount64() - state.updated <= 150 && activationDown();
}

bool filteredButtonDown(void* input, char* name) {
    if (name && ownsCameraInput() &&
        (std::strcmp(name, "MOUSE_POINT_ROTATION") == 0 || std::strcmp(name, "BUILDING_90_ROTATE") == 0)) return false;
    return nativeButtonDown(input, name);
}

bool filteredButtonPress(void* input, char* name) {
    if (name && ownsCameraInput() &&
        (std::strcmp(name, "MOUSE_POINT_ROTATION") == 0 || std::strcmp(name, "BUILDING_90_ROTATE") == 0)) return false;
    return nativeButtonPress(input, name);
}

float filteredAxis(void* input, char* name, int* source, float a, float b) {
    if (name && std::strcmp(name, "ZOOM") == 0) return 0;
    return nativeInputAxis(input, name, source, a, b);
}

bool swapAxis(InputAxis expected, InputAxis replacement) {
    auto* expectedPtr = reinterpret_cast<void*>(expected);
    auto* replacementPtr = reinterpret_cast<void*>(replacement);
    if (!axisSlot || *axisSlot != expectedPtr) return false;
    DWORD oldProtection;
    if (!VirtualProtect(axisSlot, sizeof(void*), PAGE_READWRITE, &oldProtection)) return false;
    const auto result = InterlockedCompareExchangePointer(axisSlot, replacementPtr, expectedPtr);
    DWORD ignored;
    VirtualProtect(axisSlot, sizeof(void*), oldProtection, &ignored);
    return result == expectedPtr;
}

volatile LONG footpathHookAttempted = 0;
void installFootpathHookOnce();

void refreshInput(void* input, HWND window, void* timer) {
    // All plugin Start callbacks have finished before the first input frame.
    // This keeps chaining safe even when EasyRoundabouts sorts before ParallelFootpaths.
    installFootpathHookOnce();
    // Release our slot before the other input hooks choose who owns this frame.
    swapAxis(filteredAxis, nativeInputAxis);
    {
        const bool ownFootpath = state.network == Network::Footpath && state.enabled &&
            GetTickCount64() - state.updated <= 150 && activationDown();
        ScopedParallelPause pause(ownFootpath ? state.controller : nullptr);
        previousRefresh(input, window, timer);
    }
    if (!state.enabled || GetTickCount64() - state.updated > 150 || !activationDown()) return;
    if (!swapAxis(nativeInputAxis, filteredAxis)) return;
    char zoom[] = "ZOOM";
    const float direction = nativeInputAxis(input, zoom, nullptr, 1.0f, 1.0f);
    if (std::isfinite(direction) && direction) state.wheelSteps += direction > 0 ? 1 : -1;
}

bool extent(const Point& a, const Point& b, float limit) {
    return std::hypot(a.x - b.x, a.z - b.z) <= limit;
}

bool ground(Point& point, void* terrain) {
    alignas(16) const Point query = point;
    point.y = terrainHeight(terrain, &query);
    return std::isfinite(point.y);
}

bool readNode(const unsigned char* planner, size_t field, Point& point) {
    const auto* node = read<const unsigned char*>(planner, field);
    if (!node || !host->readablePtr(node, 4 + sizeof(Point))) return false;
    point = read<Point>(node, 4);
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

float gridSpacing(void* terrain) {
    if (!terrainSize || !terrainResolution) return 0;
    Point2 size{};
    terrainSize(terrain, &size);
    const int resolution = terrainResolution(terrain);
    if (resolution < 2 || !std::isfinite(size.x) || !std::isfinite(size.y) ||
        size.x <= 0 || std::abs(size.x - size.y) > 0.01f) return 0;
    const float spacing = size.x / static_cast<float>(resolution);
    return spacing >= 1 && spacing <= 100 ? spacing : 0;
}

bool updateRadius(ToolState& tool, float grid, Network network, float wheel) {
    if (!std::isfinite(grid) || grid <= 0 || !std::isfinite(wheel)) return false;
    // Wheel movement is a fifth of a cell. Pedestrians also allow the proven 1.2G radius.
    const double minimum = network == Network::Rail ? 50.0 : 15.0;
    const int low = network == Network::Footpath
        ? std::max(6, static_cast<int>(std::ceil(5.0 / grid * 5)))
        : static_cast<int>(std::ceil(minimum / grid)) * 5;
    const int high = static_cast<int>(std::floor((network == Network::Rail ? 500.0 : 100.0) / grid)) * 5;
    if (low > high) return false;
    const int steps = static_cast<int>(std::clamp(std::round(wheel), -10000.0f, 10000.0f));
    tool.radiusTick = std::clamp(tool.radiusTick + steps, low, high);
    tool.gridCell = grid;
    tool.radius = static_cast<float>(static_cast<double>(tool.radiusTick) * grid / 5.0);
    return true;
}

struct Ring {
    std::array<Point, 4 * maxArcSpans> points{};
    size_t spans = 0;
    Point center{};
    float radius = 0;
    float halfWidth = 3.5f;
    float gridCell = 0;
};

struct Preview {
    Ring ring;
    Point cursor{};
    ULONGLONG updated = 0;
    uint64_t serial = 0;
};
SRWLOCK previewLock = SRWLOCK_INIT;
Preview preview;

bool makeRing(Point center, float radius, void* terrain, Ring& ring) {
    if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
        !std::isfinite(radius) || radius < 5.0f || radius > 500.0f) return false;
    constexpr float halfPi = 1.57079632679f;
    ring.center = center;
    ring.radius = radius;
    ring.spans = static_cast<size_t>(std::ceil(radius * halfPi / 2.0f));
    if (ring.spans > maxArcSpans) return false;
    for (size_t i = 0; i < ring.spans * 4; ++i) {
        const float angle = halfPi * static_cast<float>(i) / static_cast<float>(ring.spans);
        Point point{center.x + radius * std::cos(angle), center.y, center.z + radius * std::sin(angle)};
        if (!ground(point, terrain)) return false;
        ring.points[i] = point;
    }
    return true;
}

using Object = unsigned char*;
struct EdgeList { Object* begin; Object* end; };

bool getEdges(Object planner, EdgeList& edges) {
    edges = read<EdgeList>(planner, edgesOffset);
    const auto begin = reinterpret_cast<uintptr_t>(edges.begin);
    const auto end = reinterpret_cast<uintptr_t>(edges.end);
    if (end < begin || (end - begin) % sizeof(Object) || end - begin > 4'000'000 * sizeof(Object)) return false;
    return begin == end || (begin && host->readablePtr(edges.begin, end - begin));
}

bool pointOf(Object node, Point& point) {
    if (!node || !host->readablePtr(node, 4 + sizeof(Point))) return false;
    point = read<Point>(node, 4);
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

bool samePoint(const Point& actual, const Point& wanted, float tolerance) {
    return extent(actual, wanted, tolerance) && std::abs(actual.y - wanted.y) <= tolerance;
}

bool crossesClearance(const Point& a, const Point& b, const Point& center, float radius) {
    const double dx = static_cast<double>(b.x) - a.x;
    const double dz = static_cast<double>(b.z) - a.z;
    const double length2 = dx * dx + dz * dz;
    const double ax = static_cast<double>(a.x) - center.x;
    const double az = static_cast<double>(a.z) - center.z;
    const double bx = static_cast<double>(b.x) - center.x;
    const double bz = static_cast<double>(b.z) - center.z;
    const double t = length2 == 0 ? 0 : std::clamp(-(ax * dx + az * dz) / length2, 0.0, 1.0);
    const double nearest = std::hypot(ax + t * dx, az + t * dz);
    const double farthest = std::max(std::hypot(ax, az), std::hypot(bx, bz));
    return nearest < radius + 10 && farthest > radius - 10;
}

bool clearOfExistingRoads(const EdgeList& edges, const Point& center, float radius) {
    for (auto it = edges.begin; it != edges.end; ++it) {
        auto* edge = *it;
        if (!edge || !host->readablePtr(edge, edgeEndOffset + sizeof(Object))) return false;
        Point start, end;
        if (!pointOf(read<Object>(edge, edgeStartOffset), start) ||
            !pointOf(read<Object>(edge, edgeEndOffset), end)) return false;
        const auto* begin = read<const Sample*>(edge, 0x08);
        const auto* limit = read<const Sample*>(edge, 0x10);
        const auto firstAddress = reinterpret_cast<uintptr_t>(begin);
        const auto lastAddress = reinterpret_cast<uintptr_t>(limit);
        if (lastAddress < firstAddress || (lastAddress - firstAddress) % sizeof(Sample) ||
            lastAddress - firstAddress > 8192 * sizeof(Sample) ||
            (firstAddress != lastAddress && !host->readablePtr(begin, lastAddress - firstAddress))) return false;
        Point previous = start;
        for (auto sample = begin; sample != limit; ++sample) {
            if (crossesClearance(previous, sample->position, center, radius)) return false;
            previous = sample->position;
        }
        if (crossesClearance(previous, end, center, radius)) return false;
    }
    return true;
}

#include "JunctionGeometry.inl"

bool boxCrossesRing(const Point& low, const Point& high, const Ring& ring) {
    const double nearX = std::max({double(low.x-ring.center.x), 0.0, double(ring.center.x-high.x)});
    const double nearZ = std::max({double(low.z-ring.center.z), 0.0, double(ring.center.z-high.z)});
    const double farX = std::max(std::abs(double(low.x)-ring.center.x), std::abs(double(high.x)-ring.center.x));
    const double farZ = std::max(std::abs(double(low.z)-ring.center.z), std::abs(double(high.z)-ring.center.z));
    // Include the road/track half-width and a margin for native endpoint tolerances.
    const double outer = ring.radius + ring.halfWidth + 1.0;
    const double inner = std::max(0.0, double(ring.radius-ring.halfWidth-1.0f));
    return nearX*nearX + nearZ*nearZ <= outer*outer && farX*farX + farZ*farZ >= inner*inner;
}

bool buildingFootprintCrossesRing(Object buildings, Object definition, Object fragment,
                                  const Ring& ring, bool& valid) {
    valid = false;
    // Match the engine's point collision query: translate by the instance position,
    // then use its indexed inverse yaw matrix and the model's local bounding box.
    const auto* matrix = buildings + 0x94 + size_t(fragment[0x1c]) * 0xa8;
    if (!host->readablePtr(matrix, 16 * sizeof(float))) return true;
    float m[16];
    std::memcpy(m, matrix, sizeof(m));
    for (float value : m) if (!std::isfinite(value)) return true;
    if (std::abs(m[0]*m[0]+m[8]*m[8]-1) > 0.001f ||
        std::abs(m[2]*m[2]+m[10]*m[10]-1) > 0.001f ||
        std::abs(m[0]*m[2]+m[8]*m[10]) > 0.001f ||
        std::abs(m[4]) > 0.001f || std::abs(m[6]) > 0.001f ||
        std::abs(m[3])+std::abs(m[7])+std::abs(m[11]) > 0.001f || std::abs(m[15]-1) > 0.001f) return true;
    const auto origin = read<Point>(fragment, 0x10);
    const double x = double(ring.center.x)-origin.x, y = double(ring.center.y)-origin.y,
                 z = double(ring.center.z)-origin.z;
    Ring local;
    local.center = {static_cast<float>(x*m[0]+y*m[4]+z*m[8]+m[12]), 0,
                    static_cast<float>(x*m[2]+y*m[6]+z*m[10]+m[14])};
    local.radius = ring.radius;
    local.halfWidth = ring.halfWidth;
    if (!std::isfinite(local.center.x) || !std::isfinite(local.center.z)) return true;
    bool intersects = false;
    for (const size_t offset : {size_t(0x58), size_t(0xa0)}) {
        auto* model = read<Object>(definition, offset);
        if (!model && offset == 0xa0) continue;
        if (!model || !host->readablePtr(model, 0x8c)) return true;
        auto low = read<Point>(model, 0x74), high = read<Point>(model, 0x80);
        if (definition[0x45f]) { const float oldLow = low.z; low.z = -high.z; high.z = -oldLow; }
        if (!std::isfinite(low.x) || !std::isfinite(low.z) || !std::isfinite(high.x) ||
            !std::isfinite(high.z) || low.x > high.x || low.z > high.z) return true;
        intersects = intersects || boxCrossesRing(low, high, local);
    }
    valid = true;
    return intersects;
}

bool clearOfBuildings(const Ring& ring) {
    if (!buildingTypeCount || !buildingFragmentCount || !buildingType || !buildingFragment) {
        host->log("[Easy Roundabouts] Ring rejected: building collision API unavailable.");
        return false;
    }
    const auto* world = read<const unsigned char*>(host->exeBase, worldPointerRva);
    if (!world || !host->readablePtr(world + buildingsOffset, sizeof(void*))) return false;
    auto* buildings = read<void*>(world, buildingsOffset);
    if (!buildings || !host->readablePtr(buildings, sizeof(void*))) return false;
    const unsigned types = buildingTypeCount(buildings);
    if (types > 65536) return false;
    size_t visited = 0, broadOnly = 0;
    for (unsigned type = 0; type < types; ++type) {
        auto* definition = buildingType(buildings, static_cast<int>(type));
        if (!definition || !host->readablePtr(definition, 0x2325)) return false;
        // This is the same non-collidable-type flag used by Collision2DBBox.
        if (definition[0x2324]) continue;
        const int count = buildingFragmentCount(buildings, static_cast<int>(type));
        if (count < 0 || visited + static_cast<size_t>(count) > 4'000'000) return false;
        visited += static_cast<size_t>(count);
        for (int i = 0; i < count; ++i) {
            auto* fragment = buildingFragment(buildings, static_cast<int>(type), i);
            if (!fragment || !host->readablePtr(fragment, 0x55)) return false;
            if (fragment[0x54] == 1) continue; // deleted instance, as in the native query
            const auto low = read<Point>(fragment, 0x20);
            const auto high = read<Point>(fragment, 0x2c);
            if (!std::isfinite(low.x) || !std::isfinite(low.z) || !std::isfinite(high.x) ||
                !std::isfinite(high.z) || low.x > high.x || low.z > high.z) return false;
            if (boxCrossesRing(low, high, ring)) {
                bool valid = false;
                if (buildingFootprintCrossesRing(static_cast<Object>(buildings), definition, fragment, ring, valid)) {
                    host->log("[Easy Roundabouts] Ring rejected: building %s (type %u, instance %d, rotation %u, bounds %.2f/%.2f to %.2f/%.2f).",
                        valid ? "rotated footprint intersects circumference" : "footprint data unavailable",
                        type, i, unsigned(fragment[0x1c]), low.x, low.z, high.x, high.z);
                    return false;
                }
                ++broadOnly;
            }
        }
    }
    if (broadOnly) host->log("[Easy Roundabouts] Cleared %zu broad building overlaps using rotated footprints.", broadOnly);
    return true;
}

void drawRing(const Ring& ring, const Point& cursor) {
    if (!nativeDrawLine) return;
    void* context = host->exeBase + debugDrawContextRva;
    const auto count = ring.spans * 4;
    for (size_t i = 0; i < count; ++i) {
        alignas(16) Point a = ring.points[i];
        alignas(16) Point b = ring.points[(i + 1) % count];
        a.y += 0.35f;
        b.y += 0.35f;
        nativeDrawLine(context, &a, &b, 0xff38e9fd, nullptr);
        for (float side : {-ring.halfWidth, ring.halfWidth}) {
            alignas(16) Point innerA = a;
            alignas(16) Point innerB = b;
            innerA.x += side * (a.x - ring.center.x) / ring.radius;
            innerA.z += side * (a.z - ring.center.z) / ring.radius;
            innerB.x += side * (b.x - ring.center.x) / ring.radius;
            innerB.z += side * (b.z - ring.center.z) / ring.radius;
            nativeDrawLine(context, &innerA, &innerB, 0xff38e9fd, nullptr);
        }
    }
    alignas(16) Point center = ring.center;
    center.y += 0.5f;
    alignas(16) Point right{center.x + 2, center.y, center.z};
    alignas(16) Point left{center.x - 2, center.y, center.z};
    alignas(16) Point up{center.x, center.y, center.z + 2};
    alignas(16) Point down{center.x, center.y, center.z - 2};
    nativeDrawLine(context, &left, &right, 0xffffffff, nullptr);
    nativeDrawLine(context, &up, &down, 0xffffffff, nullptr);
    alignas(16) Point rim = ring.points[0];
    const float distance = std::hypot(cursor.x - center.x, cursor.z - center.z);
    if (distance > 0.01f) {
        const float angle = std::atan2(cursor.z - center.z, cursor.x - center.x);
        constexpr float tau = 6.28318530718f;
        const size_t index = static_cast<size_t>((angle < 0 ? angle + tau : angle) / tau * count) % count;
        rim = ring.points[index];
    }
    rim.y += 0.5f;
    nativeDrawLine(context, &center, &rim, 0xffffffff, nullptr);
}

void publishPreview(const Ring& ring, const Point& cursor) {
    AcquireSRWLockExclusive(&previewLock);
    preview.ring = ring;
    preview.cursor = cursor;
    preview.updated = GetTickCount64();
    ++preview.serial;
    ReleaseSRWLockExclusive(&previewLock);
}

void diameterLabel(const Ring& ring, wchar_t* buffer, size_t count) {
    if (!(ring.gridCell > 0)) { if (count) buffer[0] = 0; return; }
    const double cells = 2.0 * ring.radius / ring.gridCell;
    const bool whole = std::abs(cells - std::round(cells)) < 0.0001;
    std::swprintf(buffer, count, whole ? L"%.0f" : L"%.1f", cells);
}

bool cameraBasis(const Point& position, const Point& lookAt, const Point& upHint, LabelBasis& basis) {
    const auto normalize = [](Point& p) {
        const double length = std::sqrt(double(p.x)*p.x + double(p.y)*p.y + double(p.z)*p.z);
        if (!std::isfinite(length) || length < 0.001) return false;
        p.x /= length; p.y /= length; p.z /= length;
        return true;
    };
    const auto cross = [](const Point& a, const Point& b) {
        return Point{a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
    };
    Point forward{lookAt.x-position.x, lookAt.y-position.y, lookAt.z-position.z};
    Point up = upHint;
    if (!normalize(forward) || !normalize(up)) return false;
    // The renderer uses a left-handed view: screen right = up cross forward.
    Point right = cross(up, forward);
    if (!normalize(right)) return false;
    up = cross(forward, right);
    if (!normalize(up)) return false;
    basis = {right, up};
    return true;
}

LabelBasis labelCameraBasis() {
    LabelBasis basis;
    if (!renderCamera || !cameraPosition || !cameraLookAt || !cameraUp) return basis;
    auto* camera = renderCamera(host->exeBase + debugDrawContextRva);
    if (!camera || !host->readablePtr(camera, sizeof(void*))) return basis;
    alignas(16) Point position{}, lookAt{}, up{};
    cameraPosition(camera, &position);
    cameraLookAt(camera, &lookAt);
    cameraUp(camera, &up);
    cameraBasis(position, lookAt, up, basis);
    return basis;
}

Point labelPoint(const Point& anchor, const LabelBasis& basis, float x, float y) {
    return {anchor.x + basis.right.x*x + basis.up.x*y,
            anchor.y + basis.right.y*x + basis.up.y*y,
            anchor.z + basis.right.z*x + basis.up.z*y};
}

void drawDiameter(const Ring& ring) {
    if (!nativeDrawLine || !(ring.gridCell > 0)) return;
    const auto* world = read<const unsigned char*>(host->exeBase, worldPointerRva);
    if (!world || !host->readablePtr(world + terrainOffset, sizeof(void*))) return;
    auto* terrain = read<void*>(world, terrainOffset);
    if (!terrain) return;
    // Keep the glyph plane aligned with the camera, independently of terrain and compass heading.
    const LabelBasis basis = labelCameraBasis();
    Point anchor = ring.center;
    if (!ground(anchor, terrain)) return;
    anchor.y += 0.8f;
    const float height = std::clamp(ring.radius * 0.08f, 2.0f, 10.0f);
    const auto line = [&](float x1, float y1, float x2, float y2, float origin, float baseline) {
        alignas(16) Point a = labelPoint(anchor, basis, origin + x1 * height, baseline + y1 * height);
        alignas(16) Point b = labelPoint(anchor, basis, origin + x2 * height, baseline + y2 * height);
        nativeDrawLine(host->exeBase + debugDrawContextRva, &a, &b, 0xffffff40, nullptr);
    };
    const auto text = [&](const wchar_t* value, float baseline) {
        const size_t length = std::wcslen(value);
        float x = -(static_cast<float>(length) * 0.8f - 0.2f) * height / 2;
        constexpr float segments[7][4] = {
            {0,1,0.6f,1}, {0.6f,1,0.6f,0.5f}, {0.6f,0.5f,0.6f,0},
            {0,0,0.6f,0}, {0,0.5f,0,0}, {0,1,0,0.5f}, {0,0.5f,0.6f,0.5f}
        };
        constexpr unsigned digits[10] = {0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x07,0x7f,0x6f};
        for (const auto* ch = value; *ch; ++ch, x += 0.8f * height) {
            const auto stroke = [&](float a, float b, float c, float d) { line(a,b,c,d,x,baseline); };
            if (*ch >= L'0' && *ch <= L'9') {
                const auto mask = digits[*ch - L'0'];
                for (unsigned i = 0; i < 7; ++i) if (mask & (1u << i))
                    stroke(segments[i][0], segments[i][1], segments[i][2], segments[i][3]);
            } else if (*ch == L'.') {
                stroke(0.25f,0,0.35f,0); stroke(0.3f,0,0.3f,0.1f);
            }
        }
    };
    wchar_t label[96]{};
    diameterLabel(ring, label, std::size(label));
    text(label, height * 1.5f);
}

// DebugDrawLine submits immediately to the engine's D3D11 immediate context.
// EndDraw also flushes panels into persistent textures, including the terrain
// mask whose blue channel is the gravel deposit. Never draw our overlay there.
bool onlyScreenTarget(ID3D11RenderTargetView* const* targets, ID3D11RenderTargetView* screen) {
    if (!screen || targets[0] != screen) return false;
    for (size_t i = 1; i < D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT; ++i)
        if (targets[i]) return false;
    return true;
}

bool previewTargetsScreen() {
    if (!previewContextSlot || !previewBackbufferSlot) return false;
    auto* context = *previewContextSlot;
    auto* screen = *previewBackbufferSlot;
    if (!context || !screen) return false;
    ID3D11RenderTargetView* targets[D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT]{};
    context->OMGetRenderTargets(D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT, targets, nullptr);
    const bool safe = onlyScreenTarget(targets, screen);
    for (auto* target : targets) if (target) target->Release();
    return safe;
}

using PreviewTargetProbe = bool (*)();
PreviewTargetProbe previewTargetProbe = previewTargetsScreen;

bool bindPreviewTarget(HMODULE engine) {
    previewContextSlot = nullptr;
    previewBackbufferSlot = nullptr;
    if (!engine) return false;
    const auto* base = reinterpret_cast<const unsigned char*>(engine);
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    const auto* pe = reinterpret_cast<const IMAGE_NT_HEADERS64*>(base + dos->e_lfanew);
    const auto resolve = [&](const char* name, size_t offset, const unsigned char (&instruction)[3]) -> void* {
        const auto* function = reinterpret_cast<const unsigned char*>(reinterpret_cast<void*>(GetProcAddress(engine, name)));
        if (!function) return nullptr;
        const auto begin = reinterpret_cast<uintptr_t>(base);
        const auto end = begin + pe->OptionalHeader.SizeOfImage;
        const auto address = reinterpret_cast<uintptr_t>(function) + offset;
        if (address < begin || address > end - 7) return nullptr;
        const auto* op = reinterpret_cast<const unsigned char*>(address);
        if (std::memcmp(op, instruction, 3)) return nullptr;
        int32_t displacement = 0;
        std::memcpy(&displacement, op + 3, sizeof(displacement));
        const auto slot = static_cast<uintptr_t>(static_cast<intptr_t>(address + 7) + displacement);
        return slot >= begin && slot <= end - sizeof(void*) ? reinterpret_cast<void*>(slot) : nullptr;
    };
    constexpr unsigned char contextLoad[] = {0x48, 0x8b, 0x0d};
    constexpr unsigned char backbufferAddress[] = {0x4c, 0x8d, 0x05};
    // Resolve the very same context used by DebugDrawLine's DrawPrimitiveDirect
    // and the live backbuffer view passed by SetRenderTargetsDefault. Read the
    // slots each time: resize recreates the backbuffer. Unknown bindings fail closed.
    previewContextSlot = static_cast<ID3D11DeviceContext**>(resolve(
        "?DrawPrimitiveDirect@C3DAPI_D3D11_DEVICE@@UEAAXW4_C3D_PRIMITIVE_TYPE@@IPEBXI@Z", 0x4a, contextLoad));
    previewBackbufferSlot = static_cast<ID3D11RenderTargetView**>(resolve(
        "?SetRenderTargetsDefault@C3DAPI_D3D11_DEVICE@@UEAAXH@Z", 0x55, backbufferAddress));
    return previewContextSlot && previewBackbufferSlot;
}

void endPanelDraw(void* panel) {
    Preview snapshot;
    bool render = false;
    static thread_local uint64_t renderedSerial = 0;
    if (activationDown()) {
        AcquireSRWLockShared(&previewLock);
        snapshot = preview;
        ReleaseSRWLockShared(&previewLock);
        render = snapshot.serial && snapshot.serial != renderedSerial &&
                 GetTickCount64() - snapshot.updated <= 150;
    }
    nativeEndPanelDraw(panel);
    if (render && previewTargetProbe && previewTargetProbe()) {
        renderedSerial = snapshot.serial;
        drawRing(snapshot.ring, snapshot.cursor);
        // Diameter strokes share the outline render stage and need no UI font.
        drawDiameter(snapshot.ring);
    }
}

bool prepareArc(Object planner, const Ring& ring, size_t arc, int kind, int surface,
                Object startNode, Object endNode) {
    const auto first = arc * ring.spans;
    const auto next = ((arc + 1) % 4) * ring.spans;
    const auto& start = ring.points[first];
    const auto& end = ring.points[next];
    nativeResetPreview(planner, planner + 0x408);
    const Point direction{};
    nativeStartRoute(planner, &start, 0, 0, -20, startNode, &direction);
    std::array<Sample, maxArcSpans> samples{};
    // Keep dense samples until the native connection checks have accepted all arcs.
    for (size_t i = 1; i < ring.spans; ++i) samples[i - 1].position = ring.points[first + i];
    const SampleList list{samples.data(), samples.data() + ring.spans - 1, samples.data() + ring.spans - 1};
    nativeBuildRoute(planner, &end, kind, surface, 0, 0, 0, &list, 0, 0);

    Point actualStart, actualEnd;
    if (planner[validOffset] != 1 ||
        !readNode(planner, startNodeOffset, actualStart) || !samePoint(actualStart, start, 0.75f) ||
        !readNode(planner, endNodeOffset, actualEnd) || !samePoint(actualEnd, end, 0.75f) ||
        bool(planner[startAttachedOffset]) != bool(startNode) ||
        bool(planner[endAttachedOffset]) != bool(endNode) ||
        (startNode && read<Object>(planner, startNodeOffset) != startNode) ||
        (endNode && read<Object>(planner, endAttachmentNodeOffset) != endNode)) {
        return false;
    }
    nativeValidateRoute(planner, 1);
    return planner[validOffset] == 1;
}

void clearHover() {
    // Native route placement uses these pick results for attachments to other networks.
    constexpr size_t pointerRvas[] = {0xa2e608, 0xa2e610, 0xa2e650, 0xa2e640, 0xa2e660, 0xa2e688, 0xa2e690, 0xa2e698};
    const uintptr_t empty = 0;
    for (auto rva : pointerRvas) std::memcpy(host->exeBase + rva, &empty, sizeof(empty));
    host->exeBase[0xa2e618] = 0;
    host->exeBase[0xa2e6a8] = 0;
}

using Baseline = std::unordered_set<Object>;

bool collectNewEdges(Object planner, const Baseline& baseline, std::vector<Object>& added) {
    EdgeList current;
    if (!getEdges(planner, current)) return false;
    added.clear();
    size_t oldCount = 0;
    for (auto it = current.begin; it != current.end; ++it) {
        if (!*it) return false;
        if (baseline.find(*it) == baseline.end()) added.push_back(*it);
        else ++oldCount;
    }
    return oldCount == baseline.size();
}

bool ringTopology(const std::vector<Object>& edges, const Point& start, const Point& end,
                  bool closed, Object& startNode, Object& endNode) {
    struct Vertex {
        Object node;
        unsigned degree = 0;
        bool reached = false;
    };
    std::vector<Vertex> vertices;
    std::vector<std::array<size_t, 2>> adjacency;
    if (edges.empty() || edges.size() > 128) return false;
    const auto index = [&](Object node) {
        const auto it = std::find_if(vertices.begin(), vertices.end(), [=](const Vertex& v) { return v.node == node; });
        if (it != vertices.end()) return static_cast<size_t>(it - vertices.begin());
        vertices.push_back({node});
        return vertices.size() - 1;
    };
    for (auto* edge : edges) {
        if (!host->readablePtr(edge, edgeEndOffset + sizeof(Object))) return false;
        const auto a = index(read<Object>(edge, edgeStartOffset));
        const auto b = index(read<Object>(edge, edgeEndOffset));
        ++vertices[a].degree;
        ++vertices[b].degree;
        adjacency.push_back({a, b});
    }
    startNode = endNode = nullptr;
    for (const auto& vertex : vertices) {
        Point actual;
        if (!pointOf(vertex.node, actual)) return false;
        if (samePoint(actual, start, 0.75f)) {
            if (startNode) return false;
            startNode = vertex.node;
        }
        if (samePoint(actual, end, 0.75f)) {
            if (endNode) return false;
            endNode = vertex.node;
        }
        const bool endpoint = !closed && (samePoint(actual, start, 0.75f) || samePoint(actual, end, 0.75f));
        if (vertex.degree != (endpoint ? 1u : 2u)) return false;
    }
    if (!startNode || !endNode || (closed != (startNode == endNode))) return false;
    vertices[index(startNode)].reached = true;
    bool changed;
    do {
        changed = false;
        for (const auto& pair : adjacency) {
            auto& a = vertices[pair[0]].reached;
            auto& b = vertices[pair[1]].reached;
            if (a != b) a = b = changed = true;
        }
    } while (changed);
    return std::all_of(vertices.begin(), vertices.end(), [](const Vertex& v) { return v.reached; });
}

bool rollback(Object planner, const Baseline& baseline) {
    std::vector<Object> live;
    if (!collectNewEdges(planner, baseline, live)) {
        host->log("[Easy Roundabouts] Road list changed unexpectedly; automatic rollback stopped.");
        return false;
    }
    size_t count = 0;
    while (!live.empty() && count++ < 128) {
        auto* edge = live.back();
        const auto before = live.size();
        // Removal can also delete or merge neighboring pieces from this placement.
        nativeRemoveEdge(planner, edge, 1, -1, 1);
        if (!collectNewEdges(planner, baseline, live) || live.size() >= before) break;
    }
    host->log("[Easy Roundabouts] Rollback: %zu new edges remain.", live.size());
    return live.empty();
}

bool splitOpenRing(Object planner, const Baseline& baseline, std::vector<Object>& added) {
    if (added.size() != 1) return true;
    auto* edge = added[0];
    if (!host->readablePtr(edge, edgeEndOffset + sizeof(Object))) return false;
    const auto begin = read<uintptr_t>(edge, 0x08);
    const auto end = read<uintptr_t>(edge, 0x10);
    if (!begin || end < begin || (end - begin) % sizeof(Sample) ||
        end - begin < 6 * sizeof(Sample) || end - begin > 8192 * sizeof(Sample)) return false;
    EdgeList edges;
    if (!getEdges(planner, edges)) return false;
    auto it = std::find(edges.begin, edges.end, edge);
    if (it == edges.end) return false;
    const int edgeIndex = static_cast<int>(it - edges.begin);
    const int sampleIndex = static_cast<int>((end - begin) / sizeof(Sample) / 2);
    // Native split inserts a genuine intermediate node and preserves road/site metadata.
    nativeResetPreview(planner, planner + 0x408);
    nativeSplitEdge(planner, edgeIndex, sampleIndex, nullptr);
    if (!collectNewEdges(planner, baseline, added) || added.size() < 2) return false;
    host->log("[Easy Roundabouts] Preserved an intermediate node before closing (%zu edges).", added.size());
    return true;
}

bool smoothSamples(const Point& start, const Point& end, const Point& center, float radius,
                   const Sample* samples, size_t count, void* terrain, std::vector<Point>& positions, bool road = false) {
    if (!samples || count < 2 || count > 8192 || radius < 5 || !std::isfinite(radius)) return false;
    constexpr double tau = 6.283185307179586;
    const auto angleOf = [&](const Point& point) {
        return std::atan2(static_cast<double>(point.z) - center.z, static_cast<double>(point.x) - center.x);
    };
    const double startAngle = angleOf(start);
    double previous = startAngle;
    double travel = 0;
    for (size_t i = 0; i < count; ++i) {
        const auto& point = samples[i].position;
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) return false;
        const double next = angleOf(point);
        travel += std::remainder(next - previous, tau);
        previous = next;
    }
    travel += std::remainder(angleOf(end) - previous, tau);
    if (std::abs(travel) < 0.05 || std::abs(travel) >= tau - 0.01) return false;
    const double length = std::abs(travel) * radius;
    const auto margin = [&](const Point& a, const Point& b) {
        const double maximum = std::min(8.0, length * 0.1);
        // Native splitting may leave the first sample exactly on its node.
        // A later node removal inserts that node into the merged sample list,
        // producing coincident XZ points at different road/terrain heights.
        const double minimum = road ? std::min(2.0, maximum) : 0.0;
        return std::clamp<double>(std::hypot(a.x - b.x, a.z - b.z), minimum, maximum);
    };
    const double from = margin(start, samples[0].position);
    const double to = margin(end, samples[count - 1].position);
    // Cars ignore intervals <= 3 m. Reduce only the completed road geometry,
    // after native short-edge connection checks have finished. Keep both margins.
    const size_t outputCount = road
        ? std::min(count, std::max<size_t>(2, static_cast<size_t>((length - from - to) / 3.25) + 1))
        : count;
    positions.resize(outputCount);
    for (size_t i = 0; i < outputCount; ++i) {
        const double distance = from + (length - from - to) * i / (outputCount - 1);
        const double angle = startAngle + travel * distance / length;
        auto& point = positions[i];
        point = {center.x + radius * static_cast<float>(std::cos(angle)), center.y,
                 center.z + radius * static_cast<float>(std::sin(angle))};
        if (!ground(point, terrain)) return false;
    }
    return true;
}

bool smoothRing(Object planner, const std::vector<Object>& edges, const Ring& ring) {
    const auto* world = read<const unsigned char*>(host->exeBase, worldPointerRva);
    if (!world || !host->readablePtr(world + terrainOffset, sizeof(void*))) return false;
    auto* terrain = read<void*>(world, terrainOffset);
    if (!terrain || !host->readablePtr(terrain, sizeof(void*))) return false;
    struct Repair {
        Object edge;
        Sample* samples;
        std::vector<Point> positions;
    };
    std::vector<Repair> repairs;
    std::unordered_set<Object> nodes;
    for (auto* edge : edges) {
        Point start, end;
        const auto a = read<Object>(edge, edgeStartOffset);
        const auto b = read<Object>(edge, edgeEndOffset);
        if (!pointOf(a, start) || !pointOf(b, end)) return false;
        const auto begin = read<uintptr_t>(edge, 0x08);
        const auto limit = read<uintptr_t>(edge, 0x10);
        if (!begin || limit <= begin || (limit - begin) % sizeof(Sample) ||
            limit - begin > 8192 * sizeof(Sample) || !host->readablePtr(reinterpret_cast<void*>(begin), limit - begin)) return false;
        Repair repair{edge, reinterpret_cast<Sample*>(begin), {}};
        if (!smoothSamples(start, end, ring.center, ring.radius, repair.samples,
                           (limit - begin) / sizeof(Sample), terrain, repair.positions, read<int>(planner, 0x258) == 0)) return false;
        repairs.push_back(std::move(repair));
        nodes.insert(a);
        nodes.insert(b);
    }
    for (auto& repair : repairs) {
        for (size_t i = 0; i < repair.positions.size(); ++i) {
            // Preserve the engine-owned second triple and the native lane/site metadata.
            repair.samples[i].position = repair.positions[i];
        }
        // Sample is a trivial 24-byte record. Shrink the live range in the
        // existing engine allocation; retain its begin/capacity and allocator.
        const auto end = repair.samples + repair.positions.size();
        std::memcpy(repair.edge + 0x10, &end, sizeof(end));
    }
    for (auto* node : nodes) nativeRefreshNode(planner, node);
    for (auto& repair : repairs) nativeRebuildEdge(planner, repair.edge, 0, 1, nullptr);
    host->log("[Easy Roundabouts] Resampled %zu edges on the circle and rebuilt road geometry.", repairs.size());
    return true;
}

bool clearOfOtherNetworks(Object controller, Object selectedPlanner, const Ring& ring) {
    if (!controller) return true; // Geometry-only callers have no tool controller.
    for (const auto offset : {roadPlannerOffset, railPlannerOffset, footpathPlannerOffset}) {
        if (!host->readablePtr(controller + offset, sizeof(Object))) return false;
        auto* other = read<Object>(controller, offset);
        if (!other || other == selectedPlanner) continue;
        EdgeList edges;
        if (!getEdges(other, edges) || !clearOfExistingRoads(edges, ring.center, ring.radius)) {
            const char* network = offset == roadPlannerOffset ? "road" : offset == railPlannerOffset ? "railway" : "footpath";
            host->log("[Easy Roundabouts] Ring rejected: existing %s near circumference.", network);
            return false;
        }
    }
    return true;
}

bool placeRing(Object planner, const Ring& ring, const Point& center, int kind, int surface,
               Object controller = nullptr) {
    if (!clearOfOtherNetworks(controller, planner, ring)) return false;
    EdgeList initial;
    if (!getEdges(planner, initial) || !clearOfExistingRoads(initial, center, state.radius)) {
        host->log("[Easy Roundabouts] Ring rejected: existing road near circumference.");
        return false;
    }
    if (!clearOfBuildings(ring)) return false;
    Baseline baseline;
    for (auto it = initial.begin; it != initial.end; ++it) baseline.insert(*it);
    clearHover();
    for (size_t arc = 0; arc < 4; ++arc) {
        if (!prepareArc(planner, ring, arc, kind, surface, nullptr, nullptr)) {
            host->log("[Easy Roundabouts] Ring rejected during preflight at arc %zu/4 (%d/%d).",
                      arc + 1, read<int>(planner, 0x318), read<int>(planner, 0x31c));
            nativeResetPreview(planner, planner + 0x408);
            return false;
        }
    }

    std::vector<Object> added;
    Object firstNode = nullptr;
    Object previousNode = nullptr;
    size_t committed = 0;
    for (; committed < 4; ++committed) {
        const bool closes = committed == 3;
        if (closes && (!splitOpenRing(planner, baseline, added) ||
            !ringTopology(added, ring.points[0], ring.points[3 * ring.spans], false, firstNode, previousNode))) {
            host->log("[Easy Roundabouts] Could not preserve an intermediate node before closure.");
            break;
        }
        if (!prepareArc(planner, ring, committed, kind, surface, previousNode, closes ? firstNode : nullptr)) {
            host->log("[Easy Roundabouts] Arc %zu/4 rejected before commit (%d/%d, attached %u/%u).",
                      committed + 1, read<int>(planner, 0x318), read<int>(planner, 0x31c),
                      unsigned(planner[startAttachedOffset]), unsigned(planner[endAttachedOffset]));
            break;
        }
        nativeCommitRoute(planner, 0, 0, 0, 0, 0, 0);
        const auto& to = ring.points[((committed + 1) % 4) * ring.spans];
        if (!collectNewEdges(planner, baseline, added) ||
            !ringTopology(added, ring.points[0], to, closes, firstNode, previousNode)) {
            host->log("[Easy Roundabouts] Arc %zu/4 did not yield the expected road graph (%zu active edges).",
                      committed + 1, added.size());
            for (auto* edge : added) {
                Point a, b;
                if (!pointOf(read<Object>(edge, edgeStartOffset), a) ||
                    !pointOf(read<Object>(edge, edgeEndOffset), b)) continue;
                host->log("[Easy Roundabouts]   edge (%.2f, %.2f, %.2f) -> (%.2f, %.2f, %.2f)",
                          a.x, a.y, a.z, b.x, b.y, b.z);
            }
            break;
        }
        host->log("[Easy Roundabouts] Arc %zu/4 connected (%zu active edges).", committed + 1, added.size());
    }
    nativeResetPreview(planner, planner + 0x408);
    if (committed == 4 && !smoothRing(planner, added, ring)) {
        host->log("[Easy Roundabouts] Could not normalize final road geometry; reverting placement.");
        rollback(planner, baseline);
        clearHover();
        return false;
    }
    if (committed == 4) {
        host->log("[Easy Roundabouts] Closed ring placed at (%.1f, %.1f), radius %.0f m.",
                  center.x, center.z, state.radius);
    } else {
        rollback(planner, baseline);
    }
    clearHover();
    return committed == 4;
}

bool supportsGroundRoad(int kind) {
    // Native dispatcher: mud/gravel/asphalt (-1..2), trolleybus (3), tram (4), narrow one-way (8).
    // Surface selects variants, including standalone panel tram tracks.
    return (kind >= -1 && kind <= 4) || kind == 8;
}

bool supportsGroundRail(int kind, int surface) {
    // Dispatcher: wood, concrete, electrified concrete, electrified wood.
    return (surface == 0 && kind >= 0 && kind <= 2) || (kind == 0 && surface == 1);
}

bool supportsGroundFootpath(int kind, int surface) {
    return (surface == 0 && kind >= -1 && kind <= 2) ||
           (surface == 1 && (kind == 1 || kind == 2));
}

void networkTool(Object controller, int kind, int surface, Network network) {
    const bool railway = network == Network::Rail;
    const bool footpath = network == Network::Footpath;
    const auto originalTool = footpath ? nativeFootpathTool : railway ? nativeRailTool : nativeRoadTool;
    const auto now = GetTickCount64();
    const bool chord = activationDown();
    const bool held = host->exeBase[mouseHeldRva] != 0;
    const bool pressed = host->exeBase[mousePressedRva] != 0;
    const auto finishCapturedClick = [&]() {
        state.enabled = false;
        state.wheelSteps = 0;
        if (!held) state.swallowRelease = false;
    };
    if (!(footpath ? supportsGroundFootpath(kind, surface) : railway ? supportsGroundRail(kind, surface) : supportsGroundRoad(kind)) || controller[0xfec] || controller[0xfee] || controller[0xff3] || controller[dragOffset]) {
        if (state.swallowRelease) finishCapturedClick();
        else {
            state.enabled = false;
            originalTool(controller, kind, surface);
        }
        return;
    }
    auto* planner = read<Object>(controller, footpath ? footpathPlannerOffset : railway ? railPlannerOffset : roadPlannerOffset);
    if (!planner || !host->readablePtr(planner, endAttachedOffset + 1)) {
        if (state.swallowRelease) finishCapturedClick();
        else {
            state.enabled = false;
            originalTool(controller, kind, surface);
        }
        return;
    }
    if (state.planner != planner || state.network != network || now - state.updated > 500) {
        const bool captured = state.swallowRelease;
        if (state.planner) rememberedRadius(state.network) = state.radiusTick;
        const int radiusTick = rememberedRadius(network);
        state = {};
        state.radiusTick = radiusTick;
        state.planner = planner;
        state.swallowRelease = captured;
    }
    state.network = network;
    state.controller = controller;
    state.updated = now;
    state.enabled = chord && !keyDown(VK_ESCAPE) && !keyDown(VK_RBUTTON);
    if (!state.enabled) {
        state.wheelSteps = 0;
        state.pressHandled = pressed;
        if (state.swallowRelease) finishCapturedClick();
        else originalTool(controller, kind, surface);
        return;
    }
    if (!held && !pressed) state.swallowRelease = false;
    const float wheel = state.wheelSteps;
    state.wheelSteps = 0;
    const bool place = pressed && !state.pressHandled && !state.swallowRelease;
    state.pressHandled = pressed;
    // Capture the full click, including its release if Alt+R is released first.
    if (place) state.swallowRelease = true;
    const auto* world = read<const unsigned char*>(host->exeBase, worldPointerRva);
    if (!world || !host->readablePtr(world + terrainOffset, sizeof(void*))) return;
    auto* terrain = read<void*>(world, terrainOffset);
    if (!terrain || !host->readablePtr(terrain, sizeof(void*))) return;
    if (!updateRadius(state, gridSpacing(terrain), network, wheel)) return;
    const auto center = read<Point>(controller, cursorOffset);
    Ring ring;
    if (!makeRing(center, state.radius, terrain, ring)) return;
    ring.halfWidth = footpath ? 1.0f : railway ? 1.5f : 3.5f;
    ring.gridCell = state.gridCell;
    publishPreview(ring, center);
    if (place) {
        host->log("[Easy Roundabouts] Requested %s ring: kind %d, surface %d, radius %.0f m.",
                  footpath ? "footpath" : railway ? "railway" : "road", kind, surface, state.radius);
        ScopedParallelPause pause(footpath ? controller : nullptr);
        placeRing(planner, ring, center, kind, surface, controller);
    }
}
void roadTool(Object controller, int kind, int surface) { networkTool(controller, kind, surface, Network::Road); }
void railTool(Object controller, int kind, int surface) { networkTool(controller, kind, surface, Network::Rail); }
void footpathTool(Object controller, int kind, int surface) { networkTool(controller, kind, surface, Network::Footpath); }

// The loader's absolute FF25 jump is position independent. Copying all 14 bytes
// into a trampoline safely delegates to an earlier plugin's tool hook.
size_t footpathHookSize(const unsigned char* target) {
    if (!std::memcmp(target, railToolBytes, sizeof(railToolBytes))) return sizeof(railToolBytes);
    constexpr unsigned char jump[] = {0xff, 0x25, 0, 0, 0, 0};
    if (std::memcmp(target, jump, sizeof(jump))) return 0;
    uintptr_t destination = 0;
    std::memcpy(&destination, target + sizeof(jump), sizeof(destination));
    return destination && host->readablePtr(reinterpret_cast<void*>(destination), 1) ? 14 : 0;
}
void installFootpathHookOnce() {
    if (InterlockedCompareExchange(&footpathHookAttempted, 1, 0) != 0) return;
    void* original = nullptr;
    auto* footpathEntry = host->exeBase + footpathToolRva;
    const auto footpathBytes = footpathHookSize(footpathEntry);
    std::array<unsigned char, sizeof(railToolBytes)> expectedFootpath{};
    if (footpathBytes) std::memcpy(expectedFootpath.data(), footpathEntry, footpathBytes);
    if (footpathBytes && host->installInlineHook(footpathEntry, reinterpret_cast<void*>(&footpathTool), &original,
            expectedFootpath.data(), footpathBytes, "EasyRoundabouts.FootpathTool")) {
        nativeFootpathTool = reinterpret_cast<RoadTool>(original);
        host->log("[Easy Roundabouts] Footpath hook installed%s.", footpathBytes == 14 ? " (chained)" : "");
    } else {
        host->log("[Easy Roundabouts] Footpath hook unavailable; road and rail rings remain enabled.");
    }
}
} // namespace

extern "C" __declspec(dllexport) unsigned TsmPluginApiVersion() { return TSM_API_VERSION; }

extern "C" __declspec(dllexport) int TsmPluginInit(const TsmHost* api, TsmPluginInfo* info) {
    if (!api || !info || api->apiVersion != TSM_API_VERSION || api->structSize < sizeof(TsmHost) ||
        !api->log || !api->findIatSlot || !api->patchIat || !api->readablePtr || !api->installInlineHook ||
        !api->exeBase || api->exeSize != 0xae9000) return 1;
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(api->exeBase);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE || dos->e_lfanew <= 0 ||
        static_cast<size_t>(dos->e_lfanew) > api->exeSize - sizeof(IMAGE_NT_HEADERS64)) return 1;
    const auto* pe = reinterpret_cast<const IMAGE_NT_HEADERS64*>(api->exeBase + dos->e_lfanew);
    if (pe->Signature != IMAGE_NT_SIGNATURE || pe->FileHeader.Machine != IMAGE_FILE_MACHINE_AMD64 ||
        pe->FileHeader.TimeDateStamp != 0x6b05a574 ||
        std::memcmp(api->exeBase + roadToolRva, roadToolBytes, sizeof(roadToolBytes)) ||
        std::memcmp(api->exeBase + railToolRva, railToolBytes, sizeof(railToolBytes)) ||
        std::memcmp(api->exeBase + footpathToolRva, railToolBytes, sizeof(railToolBytes)) ||
        std::memcmp(api->exeBase + buildRouteRva, buildRouteBytes, sizeof(buildRouteBytes)) ||
        std::memcmp(api->exeBase + validateRouteRva, validateRouteBytes, sizeof(validateRouteBytes)) ||
        std::memcmp(api->exeBase + startRouteRva, startRouteBytes, sizeof(startRouteBytes)) ||
        std::memcmp(api->exeBase + commitRouteRva, commitRouteBytes, sizeof(commitRouteBytes)) ||
        std::memcmp(api->exeBase + resetPreviewRva, resetPreviewBytes, sizeof(resetPreviewBytes)) ||
        std::memcmp(api->exeBase + removeEdgeRva, removeEdgeBytes, sizeof(removeEdgeBytes)) ||
        std::memcmp(api->exeBase + splitEdgeRva, splitEdgeBytes, sizeof(splitEdgeBytes)) ||
        std::memcmp(api->exeBase + rebuildEdgeRva, rebuildEdgeBytes, sizeof(rebuildEdgeBytes)) ||
        std::memcmp(api->exeBase + refreshNodeRva, refreshNodeBytes, sizeof(refreshNodeBytes))) {
        api->log("[Easy Roundabouts] Unsupported executable. Expected game 1.2.0.9 (PE 6B05A574).");
        return 1;
    }
    auto** height = api->findIatSlot(api->exeModule, "C3DDLL64.dll",
                                  "?CollisionTerrainHeightOverPoint@C3D_TERRAIN@@QEAAMVC3DVECTOR3@@@Z");
    if (!height || !*height) return 1;
    terrainHeight = reinterpret_cast<TerrainHeight>(*height);
    auto** size = api->findIatSlot(api->exeModule, "C3DDLL64.dll",
                                 "?GetTerrainSize@C3D_TERRAIN@@QEAA?AVC3DVECTOR2@@XZ");
    auto** resolution = api->findIatSlot(api->exeModule, "C3DDLL64.dll",
                                       "?GetHeightmapSizeX@C3D_TERRAIN@@QEAAHXZ");
    if (!size || !*size || !resolution || !*resolution) return 1;
    terrainSize = reinterpret_cast<TerrainSize>(*size);
    terrainResolution = reinterpret_cast<TerrainResolution>(*resolution);
    auto** draw = api->findIatSlot(api->exeModule, "C3DDLL64.dll",
        "?DebugDrawLine@C3D_MIDDLEPOINT@@QEAAXVC3DVECTOR3@@0KPEAVC3DMATRIX@@@Z");
    if (draw) nativeDrawLine = reinterpret_cast<DrawLine>(*draw);
    if (api->engineModule) {
        const auto engine = reinterpret_cast<HMODULE>(api->engineModule);
        bindPreviewTarget(engine);
        renderCamera = reinterpret_cast<RenderCamera>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?RenderingGetCamera@C3D_MIDDLEPOINT@@QEAAPEAVC3D_CAMERA@@XZ")));
        cameraPosition = reinterpret_cast<CameraVector>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?ViewGetPosition@C3D_CAMERA@@QEAA?AVC3DVECTOR3@@XZ")));
        cameraLookAt = reinterpret_cast<CameraVector>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?ViewGetLookAt@C3D_CAMERA@@QEAA?AVC3DVECTOR3@@XZ")));
        cameraUp = reinterpret_cast<CameraVector>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?ViewGetUpVector@C3D_CAMERA@@QEAA?AVC3DVECTOR3@@XZ")));
        buildingTypeCount = reinterpret_cast<BuildingTypeCount>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?EditorGetNumTypes@C3D_BUILDING@@QEAAIXZ")));
        buildingFragmentCount = reinterpret_cast<BuildingFragmentCount>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?GetTypeNumFragments@C3D_BUILDING@@QEAAHH@Z")));
        buildingType = reinterpret_cast<BuildingType>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?GetType@C3D_BUILDING@@QEAAPEAUTYPE@1@H@Z")));
        buildingFragment = reinterpret_cast<BuildingFragment>(reinterpret_cast<void*>(GetProcAddress(engine,
            "?GetFragment@C3D_BUILDING@@QEAAPEAUFRAGMENT@1@HH@Z")));
    }
    host = api;
    if (api->configString) {
        api->configString("plugins\\EasyRoundabouts.ini", "controls", "activation", activationText,
                          sizeof(activationText), "ALT+R");
        if (!parseActivation(activationText, activation)) {
            api->log("[Easy Roundabouts] Invalid activation '%s'; using ALT+R.", activationText);
            activation = {};
            std::strcpy(activationText, "ALT+R");
        }
    }
    info->name = "Easy Roundabouts";
    info->version = "0.6.1";
    return 0;
}

extern "C" __declspec(dllexport) int TsmPluginStart() {
    nativeBuildRoute = reinterpret_cast<BuildRoute>(host->exeBase + buildRouteRva);
    nativeValidateRoute = reinterpret_cast<ValidateRoute>(host->exeBase + validateRouteRva);
    nativeStartRoute = reinterpret_cast<StartRoute>(host->exeBase + startRouteRva);
    nativeCommitRoute = reinterpret_cast<CommitRoute>(host->exeBase + commitRouteRva);
    nativeResetPreview = reinterpret_cast<ResetPreview>(host->exeBase + resetPreviewRva);
    nativeRemoveEdge = reinterpret_cast<RemoveEdge>(host->exeBase + removeEdgeRva);
    nativeSplitEdge = reinterpret_cast<SplitEdge>(host->exeBase + splitEdgeRva);
    nativeRebuildEdge = reinterpret_cast<RebuildEdge>(host->exeBase + rebuildEdgeRva);
    nativeRefreshNode = reinterpret_cast<RefreshNode>(host->exeBase + refreshNodeRva);
    void* original = nullptr;
    if (!host->installInlineHook(host->exeBase + roadToolRva, reinterpret_cast<void*>(&roadTool), &original,
                                 roadToolBytes, sizeof(roadToolBytes), "EasyRoundabouts.RoadTool")) return 1;
    nativeRoadTool = reinterpret_cast<RoadTool>(original);
    installJunctionGeometry();
    original = nullptr;
    if (host->installInlineHook(host->exeBase + railToolRva, reinterpret_cast<void*>(&railTool), &original,
                                railToolBytes, sizeof(railToolBytes), "EasyRoundabouts.RailTool")) {
        nativeRailTool = reinterpret_cast<RoadTool>(original);
    } else {
        // The road hook is already active, so the DLL must remain loaded.
        host->log("[Easy Roundabouts] Railway hook unavailable; road rings remain enabled.");
    }
    axisSlot = host->findIatSlot(host->exeModule, "C3DDLL64.dll", "?CommonInterfaceGetAxisValue@C3D_INPUT@@QEAAMPEADPEAHMM@Z");
    if (axisSlot && *axisSlot) {
        nativeInputAxis = reinterpret_cast<InputAxis>(*axisSlot);
        void* refresh = nullptr;
        if (host->patchIat(host->exeModule, "C3DDLL64.dll", "?RefreshData@C3D_INPUT@@QEAAXPEAUHWND__@@PEAVC3D_TIMER@@@Z",
                           reinterpret_cast<void*>(&refreshInput), &refresh, "EasyRoundabouts.InputFrame")) {
            previousRefresh = reinterpret_cast<RefreshInput>(refresh);
        }
    }
    if (!previousRefresh)
        host->log("[Easy Roundabouts] Input-frame hook unavailable; pedestrian rings disabled.");
    void* button = nullptr;
    if (host->patchIat(host->exeModule, "C3DDLL64.dll",
            "?CommonInterfaceGetButtonDown@C3D_INPUT@@QEAA_NPEAD@Z",
            reinterpret_cast<void*>(&filteredButtonDown), &button, "EasyRoundabouts.CameraDown"))
        nativeButtonDown = reinterpret_cast<InputButton>(button);
    button = nullptr;
    if (host->patchIat(host->exeModule, "C3DDLL64.dll",
            "?CommonInterfaceGetButtonPress@C3D_INPUT@@QEAA_NPEAD@Z",
            reinterpret_cast<void*>(&filteredButtonPress), &button, "EasyRoundabouts.CameraPress"))
        nativeButtonPress = reinterpret_cast<InputButton>(button);
    void* endDraw = nullptr;
    if (previewContextSlot && previewBackbufferSlot &&
        host->patchIat(host->exeModule, "C3DDLL64.dll", "?EndDraw@C3D_PANEL2D@@QEAAXXZ",
            reinterpret_cast<void*>(&endPanelDraw), &endDraw, "EasyRoundabouts.PreviewRender"))
        nativeEndPanelDraw = reinterpret_cast<EndPanelDraw>(endDraw);
    host->log("[Easy Roundabouts] Preview render-target guard %s; offscreen terrain/resource textures excluded.",
              previewContextSlot && previewBackbufferSlot ? "enabled" : "unavailable; preview disabled");
    host->log("[Easy Roundabouts] Building footprint guard %s.",
              buildingTypeCount && buildingFragmentCount && buildingType && buildingFragment ? "enabled" : "unavailable; placement will be rejected");
    host->log("[Easy Roundabouts] Camera-facing diameter %s.",
              renderCamera && cameraPosition && cameraLookAt && cameraUp ? "enabled" : "unavailable; using ground-plane fallback");
    host->log("[Easy Roundabouts] Camera interception %s; render-stage preview %s.",
              nativeButtonDown ? "installed" : "unavailable", nativeEndPanelDraw ? "installed" : "unavailable");
    host->log("[Easy Roundabouts] Ready. Hold %s, wheel sets radius, click LMB places ring at cursor. Wheel %s, outline %s.",
              activationText, previousRefresh ? "enabled" : "unavailable", nativeDrawLine ? "enabled" : "unavailable");
    return 0;
}
