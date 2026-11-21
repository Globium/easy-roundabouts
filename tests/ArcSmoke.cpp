#include <windows.h>
SHORT testKeyState(int key);
#define GetAsyncKeyState testKeyState
#include "../src/RoundaboutArc.cpp"
#undef GetAsyncKeyState
#include <cassert>
#include <cstdio>

namespace {
std::array<unsigned char, 0xa9d000> image;
std::array<unsigned char, 0x800> manager;
std::array<unsigned char, 20> previewStart, previewEnd;
std::array<std::array<unsigned char, 512>, 8> nodes, pieces;
std::vector<Object> active;
size_t nodeCount, pieceCount, commits, removes;
size_t failAfter;
bool duplicateClose;
bool mergeSecond;
bool mergeAll;
size_t splits;
std::array<std::array<Sample, 10>, 8> edgeSamples;
std::array<unsigned char, 0x1000> worldMemory;
std::array<unsigned char, 0xfa00> controllerMemory;
size_t rebuilds, nativeCalls;
int expectedKind = 2, expectedSurface = 3;
bool altHeld, rHeld, ctrlHeld, shiftHeld, f6Held;
size_t buttonCalls, panelCalls, lineCalls, labelCalls;
float terrainExtent = 20480;
size_t panelsAtLabel;
std::vector<Point> glyphPoints;
Matrix cameraMatrix{};
size_t cameraReads, billboardReads;

template <class T> void put(Object object, size_t offset, T value) {
    std::memcpy(object + offset, &value, sizeof(value));
}
void publish() { put(manager.data(), edgesOffset, EdgeList{active.data(), active.data() + active.size()}); }
void resetStub(Object p, Object) {
    p[validOffset] = p[startAttachedOffset] = p[endAttachedOffset] = 0;
}
void startStub(Object p, const Point* point, uintptr_t, uint8_t, int, const unsigned char* node, const Point*) {
    put(p, startNodeOffset, node ? node : previewStart.data());
    if (!node) put(previewStart.data(), 4, *point);
    p[startAttachedOffset] = node != nullptr;
}
Object nodeAt(const Point& point) {
    for (size_t i = 0; i < nodeCount; ++i)
        if (samePoint(read<Point>(nodes[i].data(), 4), point, 0.001f)) return nodes[i].data();
    return nullptr;
}
uintptr_t routeStub(Object p, const Point* point, int kind, int surface, uint8_t, uint8_t, uint8_t,
                    const SampleList* list, uint8_t, uint8_t) {
    assert(p == manager.data());
    assert(kind == expectedKind && surface == expectedSurface && list->end == list->capacity && list->end > list->begin);
    auto* node = nodeAt(*point);
    p[endAttachedOffset] = node != nullptr;
    // The engine keeps the preview endpoint and its real attachment separately.
    put(p, endNodeOffset, previewEnd.data());
    put(p, endAttachmentNodeOffset, node);
    put(previewEnd.data(), 4, *point);
    p[validOffset] = commits < failAfter;
    return 0;
}
void validateStub(Object, uint8_t) {}
Object realNode(Object node) {
    if (node != previewStart.data() && node != previewEnd.data()) return node;
    auto* created = nodes[nodeCount++].data();
    put(created, 4, read<Point>(node, 4));
    return created;
}
void setEdgeSamples(Object edge) {
    const size_t ix = (reinterpret_cast<uintptr_t>(edge) - reinterpret_cast<uintptr_t>(pieces.data())) / sizeof(pieces[0]);
    assert(ix < edgeSamples.size());
    auto& samples = edgeSamples[ix];
    const auto a = read<Point>(read<Object>(edge, edgeStartOffset), 4);
    const auto b = read<Point>(read<Object>(edge, edgeEndOffset), 4);
    const float start = std::atan2(a.z - 20, a.x - 10);
    float travel = std::atan2(b.z - 20, b.x - 10) - start;
    if (travel <= 0) travel += 6.28318530718f;
    for (size_t i = 0; i < samples.size(); ++i) {
        const float angle = start + travel * float(i + 1) / float(samples.size() + 1);
        samples[i] = {{10 + state.radius * std::cos(angle), 2, 20 + state.radius * std::sin(angle)}, {11,22,33}};
    }
    put(edge, 0x08, samples.data());
    put(edge, 0x10, samples.data() + samples.size());
}
void commitStub(Object p, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t) {
    assert(p[validOffset]);
    auto* piece = pieces[pieceCount++].data();
    put(piece, edgeStartOffset, realNode(read<Object>(p, startNodeOffset)));
    auto* end = p[endAttachedOffset] ? read<Object>(p, endAttachmentNodeOffset) : read<Object>(p, endNodeOffset);
    if (duplicateClose && commits == 3) {
        put(previewEnd.data(), 4, read<Point>(end, 4));
        end = previewEnd.data();
    }
    put(piece, edgeEndOffset, realNode(end));
    if ((mergeSecond && commits == 1) || (mergeAll && commits > 0 && commits < 3)) {
        assert(active.size() == 2);
        put(piece, edgeStartOffset, read<Object>(active.back(), edgeStartOffset));
        active.pop_back();
    }
    setEdgeSamples(piece);
    active.push_back(piece);
    publish();
    ++commits;
}
void removeStub(Object, Object piece, uint8_t, int, uint8_t) {
    const auto it = std::find(active.begin(), active.end(), piece);
    assert(it != active.end() && piece != pieces[0].data());
    active.erase(it);
    publish();
    ++removes;
}
void splitStub(Object, int edgeIndex, int sampleIndex, Object existingNode) {
    assert(edgeIndex > 0 && sampleIndex == 5 && !existingNode);
    auto* edge = active[edgeIndex];
    auto* next = pieces[pieceCount++].data();
    auto* middle = nodes[nodeCount++].data();
    put(middle, 4, Point{-25, 2, 20});
    put(next, edgeStartOffset, middle);
    put(next, edgeEndOffset, read<Object>(edge, edgeEndOffset));
    put(edge, edgeEndOffset, middle);
    setEdgeSamples(edge);
    setEdgeSamples(next);
    active.push_back(next);
    publish();
    ++splits;
}
void rebuildStub(Object, Object edge, uint8_t, uint8_t, void*) {
    auto* first = read<Sample*>(edge, 0x08);
    auto* end = read<Sample*>(edge, 0x10);
    for (; first != end; ++first) {
        assert(std::abs(std::hypot(first->position.x - 10, first->position.z - 20) - state.radius) < 0.002f);
        assert(first->tangent.x == 11 && first->tangent.y == 22 && first->tangent.z == 33);
    }
    ++rebuilds;
}
void refreshStub(Object, Object) {}
void* cameraStub(void*) { ++cameraReads; return manager.data(); }
Matrix* billboardStub(void*, Matrix* output) { ++billboardReads; *output = cameraMatrix; return output; }
void nativeToolStub(Object, int, int) { ++nativeCalls; }
bool buttonStub(void*, char*) { ++buttonCalls; return true; }
void panelStub(void*) { ++panelCalls; }
void lineStub(void*, const Point* a, const Point* b, uint32_t color, void*) {
    ++lineCalls;
    if (color == 0xffffff40) {
        ++labelCalls; panelsAtLabel = panelCalls;
        assert(std::isfinite(a->x) && std::isfinite(b->z));
        if (!renderCamera) assert(std::abs(a->y - 2.8f) < 0.001f && std::abs(b->y - 2.8f) < 0.001f);
        glyphPoints.push_back(*a); glyphPoints.push_back(*b);
    }
}
void logStub(const char*, ...) {}
int readableStub(const void* ptr, size_t) { return ptr != nullptr; }
float terrainStub(void*, const Point*) { return 2.0f; }
Point2* sizeStub(void*, Point2* result) { *result = {terrainExtent, terrainExtent}; return result; }
int resolutionStub(void*) { return 2048; }

void setup() {
    active.clear();
    nodeCount = 2;
    pieceCount = 1;
    commits = removes = 0;
    failAfter = 10;
    duplicateClose = false;
    mergeSecond = false;
    mergeAll = false;
    splits = rebuilds = nativeCalls = 0;
    state = {};
    state.radius = 35;
    roadRadiusTicks = 20; railRadiusTicks = 75;
    put(image.data(), worldPointerRva, worldMemory.data());
    put(worldMemory.data(), terrainOffset, worldMemory.data());
    put(nodes[0].data(), 4, Point{-800, 2, -800});
    put(nodes[1].data(), 4, Point{-700, 2, -800});
    put(pieces[0].data(), edgeStartOffset, nodes[0].data());
    put(pieces[0].data(), edgeEndOffset, nodes[1].data());
    active.push_back(pieces[0].data());
    publish();
}
}

SHORT testKeyState(int key) { return ((key == VK_MENU && altHeld) || (key == 'R' && rHeld) || (key == VK_CONTROL && ctrlHeld) || (key == VK_SHIFT && shiftHeld) || (key == VK_F6 && f6Held)) ? SHORT(0x8000) : 0; }

int main() {
    TsmHost api{};
    api.exeBase = image.data();
    api.readablePtr = readableStub;
    api.log = logStub;
    host = &api;
    terrainHeight = terrainStub;
    terrainSize = sizeStub;
    terrainResolution = resolutionStub;
    nativeStartRoute = startStub;
    nativeBuildRoute = routeStub;
    nativeValidateRoute = validateStub;
    nativeCommitRoute = commitStub;
    nativeRemoveEdge = removeStub;
    nativeSplitEdge = splitStub;
    nativeRebuildEdge = rebuildStub;
    nativeRefreshNode = refreshStub;
    nativeRoadTool = nativeToolStub;
    nativeRailTool = nativeToolStub;
    nativeResetPreview = resetStub;

    ActivationBinding parsed;
    assert(parseActivation(" alt + r ", parsed) && parsed.modifiers == 1 && parsed.key == 'R');
    assert(parseActivation("CONTROL+SHIFT+F6", parsed) && parsed.modifiers == 6 && parsed.key == VK_F6);
    activation = parsed;
    ctrlHeld = shiftHeld = true;
    assert(!activationDown());
    f6Held = true;
    assert(activationDown());
    shiftHeld = false;
    assert(!activationDown());
    assert(parseActivation("CTRL+ALT", parsed) && parsed.modifiers == 3 && parsed.key == 0);
    assert(parseActivation("F24", parsed) && parsed.modifiers == 0 && parsed.key == VK_F24);
    assert(parseActivation("NONE", parsed) && parsed.modifiers == 0 && parsed.key == 0);
    activation = parsed;
    assert(!activationDown());
    for (const char* invalid : {"", "ALT+", "ALT++R", "R+T", "CTRL+CTRL+R", "F25", "ALT+ESC", "ALT+MOUSE1"})
        assert(!parseActivation(invalid, parsed));
    activation = {};
    ctrlHeld = shiftHeld = f6Held = false;

    Ring ring;
    const Point center{10, 0, 20};
    for (float radius : {15.0f, 35.0f, 100.0f, 150.0f, 500.0f}) {
        assert(makeRing(center, radius, nullptr, ring));
        for (size_t i = 0; i < ring.spans * 4; ++i) {
            const auto& p = ring.points[i];
            assert(std::abs(std::hypot(p.x - center.x, p.z - center.z) - radius) < 0.002f && p.y == 2);
            assert(extent(p, ring.points[(i + 1) % (ring.spans * 4)], 2.001f));
        }
    }
    state.radius = 35;
    assert(makeRing(center, state.radius, nullptr, ring));
    assert(crossesClearance({-50, 2, 20}, {70, 2, 20}, center, 35));
    assert(!crossesClearance({5, 2, 20}, {15, 2, 20}, center, 35));

    std::array<Sample, 30> damaged{};
    for (size_t i = 0; i < damaged.size(); ++i) {
        const float angle = 4.71238898038f * float(i + 1) / float(damaged.size() + 1);
        const float error = i % 3 == 0 ? 1.0f : -0.6f;
        damaged[i].position = {10 + (35 + error) * std::cos(angle), 2, 20 + (35 + error) * std::sin(angle)};
    }
    std::swap(damaged[9], damaged[10]);
    std::vector<Point> repaired;
    assert(smoothSamples({45,2,20}, {10,2,-15}, center, 35, damaged.data(), damaged.size(), nullptr, repaired));
    double lastAngle = 0;
    for (const auto& p : repaired) {
        assert(std::abs(std::hypot(p.x-10, p.z-20)-35)<0.002f);
        double a=std::atan2(p.z-20,p.x-10);
        if(a<0) a+=6.28318530718;
        assert(a>lastAngle);
        lastAngle=a;
    }
    std::reverse(damaged.begin(), damaged.end());
    assert(smoothSamples({10,2,-15}, {45,2,20}, center, 35, damaged.data(), damaged.size(), nullptr, repaired));

    setup();
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 4 && removes == 0 && active.size() == 5 && nodeCount == 6);
    assert(read<Object>(active[1], edgeStartOffset) == read<Object>(active.back(), edgeEndOffset));

    setup();
    mergeSecond = true;
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 4 && removes == 0 && active.size() == 4 && nodeCount == 6);
    assert(read<Object>(active[1], edgeStartOffset) == read<Object>(active.back(), edgeEndOffset));

    setup();
    mergeSecond = true;
    failAfter = 2;
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 2 && removes == 1 && active.size() == 1);

    setup();
    mergeAll = true;
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 4 && splits == 1 && removes == 0 && active.size() == 4);

    setup();
    mergeAll = true;
    failAfter = 3;
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 3 && splits == 1 && removes == 2 && active.size() == 1);

    setup();
    failAfter = 0;
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 0 && removes == 0 && active.size() == 1);

    setup();
    failAfter = 2;
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 2 && removes == 2 && active.size() == 1);

    setup();
    duplicateClose = true;
    placeRing(manager.data(), ring, center, 2, 3);
    assert(commits == 4 && removes == 4 && active.size() == 1);
    setup();
    put(controllerMemory.data(), roadPlannerOffset, manager.data());
    put(controllerMemory.data(), cursorOffset, Point{10,2,20});
    image[mousePressedRva] = image[mouseHeldRva] = 0;
    altHeld = rHeld = true;
    roadTool(controllerMemory.data(), 2, 3);
    assert(commits == 0 && nativeCalls == 0 && preview.ring.center.x == 10);
    put(controllerMemory.data(), cursorOffset, Point{45,2,20});
    roadTool(controllerMemory.data(), 2, 3);
    assert(state.radius == 40 && preview.ring.center.x == 45 && commits == 0);
    state.wheelSteps = 1;
    roadTool(controllerMemory.data(), 2, 3);
    assert(state.radius == 42 && preview.ring.radius == 42);
    state.wheelSteps = -1;
    put(controllerMemory.data(), cursorOffset, Point{10,2,20});
    roadTool(controllerMemory.data(), 2, 3);
    assert(state.radius == 40);
    image[mousePressedRva] = image[mouseHeldRva] = 1;
    roadTool(controllerMemory.data(), 2, 3);
    assert(commits == 4 && rebuilds > 0 && state.swallowRelease && nativeCalls == 0);
    roadTool(controllerMemory.data(), 2, 3);
    assert(commits == 4 && nativeCalls == 0);
    image[mousePressedRva] = 0;
    altHeld = false;
    roadTool(controllerMemory.data(), 2, 3);
    assert(state.swallowRelease && commits == 4 && nativeCalls == 0);
    image[mouseHeldRva] = 0;
    roadTool(controllerMemory.data(), 2, 3);
    assert(!state.swallowRelease && nativeCalls == 0);
    roadTool(controllerMemory.data(), 2, 3);
    assert(nativeCalls == 1);

    nativeButtonDown = nativeButtonPress = buttonStub;
    nativeEndPanelDraw = panelStub;
    nativeDrawLine = lineStub;
    state.planner = manager.data();
    state.updated = GetTickCount64();
    altHeld = rHeld = true;
    char rotation[] = "MOUSE_POINT_ROTATION";
    char rotateBuilding[] = "BUILDING_90_ROTATE";
    char unrelated[] = "TOGGLE_PAUSE";
    assert(!filteredButtonDown(nullptr, rotation) && !filteredButtonPress(nullptr, rotation));
    assert(!filteredButtonDown(nullptr, rotateBuilding));
    assert(buttonCalls == 0);
    assert(filteredButtonDown(nullptr, unrelated) && buttonCalls == 1);
    rHeld = false;
    assert(filteredButtonDown(nullptr, rotation) && filteredButtonPress(nullptr, rotation) && buttonCalls == 3);
    rHeld = true;
    publishPreview(ring, {45,2,20});
    endPanelDraw(nullptr);
    assert(panelCalls == 1 && lineCalls > 300);
    const auto once = lineCalls;
    endPanelDraw(nullptr);
    assert(panelCalls == 2 && lineCalls == once);
    altHeld = false;
    publishPreview(ring, {45,2,20});
    endPanelDraw(nullptr);
    assert(panelCalls == 3 && lineCalls == once);

    // Exercise the real hooked tool, preserving every selected ground-road variant.
    for (const auto variant : {std::array<int,2>{3,0}, {3,1}, {4,0}, {4,1}, {4,2}, {8,0}}) {
        setup();
        expectedKind = variant[0]; expectedSurface = variant[1];
        altHeld = rHeld = true;
        put(controllerMemory.data(), roadPlannerOffset, manager.data());
        put(controllerMemory.data(), cursorOffset, Point{10,2,20});
        image[mousePressedRva] = image[mouseHeldRva] = 1;
        roadTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(commits == 4 && removes == 0 && nativeCalls == 0 && rebuilds > 0);
        assert(read<Object>(active[1], edgeStartOffset) == read<Object>(active.back(), edgeEndOffset));
    }
    for (int unsupported : {5, 6, 7, 9, 10, 20, 50, 51, 100, 101}) {
        setup();
        roadTool(controllerMemory.data(), unsupported, 0);
        assert(commits == 0 && nativeCalls == 1);
    }

    // Rail hook must use the rail manager, preserving type and electrification.
    for (const auto variant : {std::array<int,2>{0,0}, {1,0}, {2,0}, {0,1}}) {
        setup();
        expectedKind = variant[0]; expectedSurface = variant[1];
        put(controllerMemory.data(), roadPlannerOffset, static_cast<Object>(nullptr));
        put(controllerMemory.data(), railPlannerOffset, manager.data());
        put(controllerMemory.data(), cursorOffset, Point{10,2,20});
        image[mousePressedRva] = image[mouseHeldRva] = 0;
        altHeld = rHeld = true;
        railTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(state.railway && state.radius == 150 && preview.ring.halfWidth == 1.5f);
        state.wheelSteps = 1;
        railTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(state.radius == 152);
        state.wheelSteps = -1;
        railTool(controllerMemory.data(), expectedKind, expectedSurface);
        image[mousePressedRva] = image[mouseHeldRva] = 1;
        railTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(commits == 4 && removes == 0 && nativeCalls == 0 && rebuilds > 0);
        assert(read<Object>(active[1], edgeStartOffset) == read<Object>(active.back(), edgeEndOffset));
        // Release the activation before LMB: native track placement must stay blocked.
        altHeld = false; image[mousePressedRva] = 0;
        railTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(state.swallowRelease && nativeCalls == 0);
        image[mouseHeldRva] = 0;
        railTool(controllerMemory.data(), expectedKind, expectedSurface);
        railTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(!state.swallowRelease && nativeCalls == 1);
    }
    for (const auto variant : {std::array<int,2>{4,0}, {10,0}, {20,0}, {100,0}, {0,2}}) {
        setup();
        altHeld = rHeld = true;
        railTool(controllerMemory.data(), variant[0], variant[1]);
        assert(commits == 0 && nativeCalls == 1 && !state.enabled);
    }
    setup();
    altHeld = rHeld = true;
    image[mousePressedRva] = image[mouseHeldRva] = 0;
    railTool(controllerMemory.data(), 1, 0);
    state.wheelSteps = 1000;
    railTool(controllerMemory.data(), 1, 0);
    assert(state.radius == 500 && preview.ring.spans <= maxArcSpans);
    state.wheelSteps = -1000;
    railTool(controllerMemory.data(), 1, 0);
    assert(state.radius == 50);
    // Switching networks retains independent wheel radii.
    put(controllerMemory.data(), roadPlannerOffset, manager.data());
    put(controllerMemory.data(), railPlannerOffset, worldMemory.data());
    roadTool(controllerMemory.data(), 1, 0);
    assert(!state.railway && state.radius == 40 && preview.ring.halfWidth == 3.5f);
    state.wheelSteps = 1;
    roadTool(controllerMemory.data(), 1, 0);
    railTool(controllerMemory.data(), 1, 0);
    assert(state.railway && state.radius == 50);
    roadTool(controllerMemory.data(), 1, 0);
    assert(!state.railway && state.radius == 42);

    // Radius is indexed in fifths of the actual terrain cell, not rounded metres.
    terrainExtent = 20000;
    const float g = gridSpacing(worldMemory.data());
    assert(std::abs(g - 9.765625f) < 0.000001f);
    for (bool railway : {false, true}) {
        ToolState tool;
        tool.radiusTick = railway ? 75 : 20;
        assert(updateRadius(tool, g, railway, 0));
        const float first = tool.radius;
        assert(std::abs(first / g - std::round(first / g)) < 0.00001f);
        for (int i = 0; i < 5; ++i) assert(updateRadius(tool, g, railway, 1));
        assert(std::abs(tool.radius - first - g) < 0.00001f);
        for (int i = 0; i < 5; ++i) assert(updateRadius(tool, g, railway, -1));
        assert(tool.radius == first);
        for (int i = 0; i < 1000; ++i) assert(updateRadius(tool, g, railway, 1000));
        assert(tool.radiusTick % 5 == 0 && tool.radius <= (railway ? 500 : 100));
        const auto upper = tool.radius;
        assert(updateRadius(tool, g, railway, -1));
        assert(std::abs(upper - tool.radius - g / 5) < 0.00002f);
        assert(updateRadius(tool, g, railway, -10000));
        assert(tool.radiusTick % 5 == 0 && tool.radius >= (railway ? 50 : 15));
    }
    ToolState invalidScale;
    assert(!updateRadius(invalidScale, 0, false, 1));
    assert(!updateRadius(invalidScale, NAN, false, 1));
    assert(!updateRadius(invalidScale, g, false, NAN));
    Ring labelRing;
    labelRing.radius = 4 * g; labelRing.gridCell = g;
    wchar_t label[96]{};
    diameterLabel(labelRing, label, std::size(label));
    assert(std::wcscmp(label, L"8") == 0);
    labelRing.radius = 4.2f * g;
    diameterLabel(labelRing, label, std::size(label));
    assert(std::wcscmp(label, L"8.4") == 0);
    labelRing.radius = 4 * g;
    nativeEndPanelDraw = panelStub; nativeDrawLine = lineStub;
    altHeld = rHeld = true;
    assert(makeRing({10,2,20}, 4 * g, nullptr, labelRing));
    labelRing.gridCell = g;
    publishPreview(labelRing, {10,2,20});
    const auto previousPanels = panelCalls, previousLines = lineCalls, previousLabels = labelCalls;
    endPanelDraw(nullptr);
    assert(labelCalls == previousLabels + 7 && panelsAtLabel == previousPanels + 1 && lineCalls > previousLines);
    const auto renderedLabels = labelCalls;
    endPanelDraw(nullptr);
    assert(labelCalls == renderedLabels);
    terrainExtent = 20480;

    // The same glyph must have identical screen-plane coordinates at every yaw and pitch.
    renderCamera = cameraStub; billboardMatrix = billboardStub;
    const Point labelAnchor{10, 2.8f, 20};
    std::vector<Point> reference;
    for (float pitch : {0.0f, 0.6f, 1.57079632679f}) {
        for (float yaw : {0.0f, 1.57079632679f, 3.14159265359f, 4.71238898038f}) {
            cameraMatrix = {};
            cameraMatrix.m[0] = std::cos(yaw); cameraMatrix.m[2] = std::sin(yaw);
            cameraMatrix.m[4] = -std::sin(yaw)*std::sin(pitch);
            cameraMatrix.m[5] = std::cos(pitch);
            cameraMatrix.m[6] = std::cos(yaw)*std::sin(pitch);
            LabelBasis basis;
            assert(billboardBasis(cameraMatrix, basis));
            glyphPoints.clear();
            drawDiameter(labelRing);
            assert(glyphPoints.size() == 14);
            std::vector<Point> projected;
            const Point normal{basis.right.y*basis.up.z - basis.right.z*basis.up.y,
                               basis.right.z*basis.up.x - basis.right.x*basis.up.z,
                               basis.right.x*basis.up.y - basis.right.y*basis.up.x};
            for (const auto& p : glyphPoints) {
                const Point d{p.x-labelAnchor.x, p.y-labelAnchor.y, p.z-labelAnchor.z};
                projected.push_back({d.x*basis.right.x + d.y*basis.right.y + d.z*basis.right.z,
                                     d.x*basis.up.x + d.y*basis.up.y + d.z*basis.up.z,
                                     d.x*normal.x + d.y*normal.y + d.z*normal.z});
                assert(std::abs(projected.back().z) < 0.0001f);
            }
            if (reference.empty()) reference = projected;
            else for (size_t i = 0; i < reference.size(); ++i)
                assert(samePoint(reference[i], projected[i], 0.0001f));
        }
    }
    assert(cameraReads == 12 && billboardReads == 12);
    Matrix invalidMatrix{};
    LabelBasis basis;
    assert(!billboardBasis(invalidMatrix, basis));
    invalidMatrix.m[0] = 1; invalidMatrix.m[4] = 1;
    assert(!billboardBasis(invalidMatrix, basis));
    invalidMatrix.m[4] = 0; invalidMatrix.m[5] = NAN;
    assert(!billboardBasis(invalidMatrix, basis));

    std::puts("Camera-facing glyphs across yaw/pitch, grid fifths, whole-grid endpoints, diameter line glyphs, rail hook, independent radii, extended geometry, ground-road variants (trolleybus, tram, narrow one-way), configurable key binding, camera suppression, render-stage preview, wheel radius, single-click placement, seam resampling, closure, and rollback passed.");
}
