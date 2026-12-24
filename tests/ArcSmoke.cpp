#include <windows.h>
SHORT testKeyState(int key);
#define GetAsyncKeyState testKeyState
#include "../src/EasyRoundabouts.cpp"
#undef GetAsyncKeyState
#include <cassert>
#include <cstdio>

namespace {
std::array<unsigned char, 0xae9000> image;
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
std::array<unsigned char, 0x1200> worldMemory;
std::array<unsigned char, 0xfb00> controllerMemory;
size_t rebuilds, nativeCalls;
int expectedKind = 2, expectedSurface = 3;
bool altHeld, rHeld, ctrlHeld, shiftHeld, f6Held;
size_t buttonCalls, panelCalls, lineCalls, labelCalls;
float terrainExtent = 20480;
size_t panelsAtLabel;
std::vector<Point> glyphPoints;
Point viewPosition{}, viewLookAt{}, viewUpHint{};
size_t cameraReads, vectorReads;
struct VisualPiece {CurvePoint from,to,center;bool arc,positive;};
std::vector<VisualPiece> visualPieces;
size_t centerFallbacks=0;
Object visualCurveStart(Object curve,const CurvePoint* start) {
    std::memset(curve,0,0x40);
    std::memcpy(curve,start,sizeof(*start));
    std::memcpy(curve+0x10,start,sizeof(*start));
    visualPieces.clear();return curve;
}
bool visualCurveLine(Object curve,const CurvePoint* to,double) {
    const auto from=read<CurvePoint>(curve,0x10);
    visualPieces.push_back({from,*to,{},false,false});
    std::memcpy(curve+0x10,to,sizeof(*to));return true;
}
bool visualCurveArc(Object curve,const CurvePoint* center,const CurvePoint* to,bool positive,double) {
    const auto from=read<CurvePoint>(curve,0x10);
    visualPieces.push_back({from,*to,*center,true,positive});
    std::memcpy(curve+0x10,to,sizeof(*to));return true;
}
bool visualCenterFallback(Object,Object,const double*,const double*,int) {++centerFallbacks;return false;}
std::array<std::array<unsigned char,0x2330>,2> mockBuildingTypes;
std::array<std::array<unsigned char,0x118>,4> mockFragments;
std::array<std::array<unsigned char,0x90>,2> mockBuildingModels;
unsigned mockTypeCount;
std::array<int,2> mockFragmentCounts;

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
    if (state.network == Network::Footpath) assert(controllerMemory[parallelModeOffset] == 0);
    assert(kind == expectedKind && surface == expectedSurface && list->end == list->capacity && list->end > list->begin);
    // Native short-edge connection checks need the original dense input.
    Point previous = read<Point>(read<Object>(p, startNodeOffset), 4);
    for (auto* sample = list->begin; sample != list->end; ++sample) {
        assert(extent(previous, sample->position, 2.001f));
        previous = sample->position;
    }
    assert(extent(previous, *point, 2.001f));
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
Point* cameraPositionStub(void*, Point* output) { ++vectorReads; *output = viewPosition; return output; }
Point* cameraLookAtStub(void*, Point* output) { ++vectorReads; *output = viewLookAt; return output; }
Point* cameraUpStub(void*, Point* output) { ++vectorReads; *output = viewUpHint; return output; }
unsigned typesStub(void*) { return mockTypeCount; }
int fragmentsStub(void*, int type) { return mockFragmentCounts.at(type); }
Object typeStub(void*, int type) { return mockBuildingTypes.at(type).data(); }
Object fragmentStub(void*, int, int i) { return mockFragments.at(i).data(); }
void nativeToolStub(Object, int, int) { ++nativeCalls; }
size_t deferredHookCalls = 0;
int deferredHookStub(void* target, void* detour, void** trampoline,
                     const unsigned char* expected, size_t stolen, const char* label) {
    assert(target == image.data() + footpathToolRva);
    assert(detour == reinterpret_cast<void*>(&footpathTool));
    assert(stolen == 14 && !std::memcmp(target, expected, stolen));
    assert(std::strcmp(label, "EasyRoundabouts.FootpathTool") == 0);
    *trampoline = reinterpret_cast<void*>(&nativeToolStub);
    ++deferredHookCalls;
    return 1;
}
bool buttonStub(void*, char*) { ++buttonCalls; return true; }
bool screenTarget = true;
int targetAfterFlush = -1;
bool targetStub() { return screenTarget; }
void panelStub(void*) {
    ++panelCalls;
    if (targetAfterFlush >= 0) screenTarget = targetAfterFlush != 0;
}
void lineStub(void*, const Point* a, const Point* b, uint32_t color, void*) {
    assert(screenTarget); // A line on an offscreen terrain mask would paint gravel.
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
    mockTypeCount = 0; mockFragmentCounts = {}; mockBuildingTypes = {}; mockFragments = {}; mockBuildingModels = {};
    std::array<float,16> inverseYaw{};
    inverseYaw[0] = inverseYaw[5] = inverseYaw[10] = inverseYaw[15] = 1;
    put(worldMemory.data(), 0x94, inverseYaw);
    state.radius = 35;
    for (const auto offset : {roadPlannerOffset, railPlannerOffset, footpathPlannerOffset})
        put(controllerMemory.data(), offset, manager.data());
    roadRadiusTicks = 20; railRadiusTicks = 75; footpathRadiusTicks = 10;
    put(image.data(), worldPointerRva, worldMemory.data());
    put(worldMemory.data(), terrainOffset, worldMemory.data());
    put(worldMemory.data(), buildingsOffset, worldMemory.data());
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
    footpathHookAttempted = 1; // Tool tests set their native handler explicitly.
    terrainHeight = terrainStub;
    terrainSize = sizeStub;
    terrainResolution = resolutionStub;
    buildingTypeCount = typesStub; buildingFragmentCount = fragmentsStub;
    buildingType = typeStub; buildingFragment = fragmentStub;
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
    nativeFootpathTool = nativeToolStub;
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
    for (float radius : {5.0f, 9.765625f, 15.0f, 35.0f, 100.0f, 150.0f, 500.0f}) {
        assert(makeRing(center, radius, nullptr, ring));
        for (size_t i = 0; i < ring.spans * 4; ++i) {
            const auto& p = ring.points[i];
            assert(std::abs(std::hypot(p.x - center.x, p.z - center.z) - radius) < 0.002f && p.y == 2);
            assert(extent(p, ring.points[(i + 1) % (ring.spans * 4)], 2.001f));
        }
    }
    // Cover every supported road radius tick, including the minimum, with
    // all four construction arcs. The preview remains at its finer spacing.
    setup();
    for (int tick = 8; tick <= 256; ++tick) {
        assert(makeRing(center, tick * 1.953125f, nullptr, ring));
        for (size_t arc = 0; arc < 4; ++arc)
            assert(prepareArc(manager.data(), ring, arc, expectedKind, expectedSurface, nullptr, nullptr));
        assert(ring.spans - 1 > 8); // Includes the former 6.4-diameter failure.
        std::vector<Sample> dense(ring.spans - 1);
        for (size_t i = 0; i < dense.size(); ++i) dense[i].position = ring.points[i + 1];
        std::vector<Point> driving;
        for (int reverse = 0; reverse < 2; ++reverse) {
            const auto& start = ring.points[reverse ? ring.spans : 0];
            const auto& end = ring.points[reverse ? 0 : ring.spans];
            if (reverse) std::reverse(dense.begin(), dense.end());
            assert(smoothSamples(start, end, center, ring.radius, dense.data(), dense.size(), nullptr, driving, true));
            assert(driving.size() < dense.size() && driving.size() >= 2);
            for (size_t i = 1; i < driving.size(); ++i) {
                assert(std::hypot(driving[i].x - driving[i-1].x, driving[i].z - driving[i-1].z) > 3.0f);
                assert(std::abs(std::hypot(driving[i].x-center.x, driving[i].z-center.z)-ring.radius)<0.002f);
            }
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

    // Native splits can include the endpoint itself among the samples.
    // Node removal then inserts the endpoint again. Leave horizontal clearance
    // so different node/road heights cannot create a vertical duplicate segment.
    for (bool reverse : {false, true}) {
        const Point a{45, 2, 20}, b{10, 2, 55};
        std::array<Sample, 30> splitSamples{};
        for (size_t i = 0; i < splitSamples.size(); ++i) {
            const float angle = 1.57079632679f * float(i) / float(splitSamples.size()-1);
            splitSamples[i].position = {10 + 35 * std::cos(angle), 2, 20 + 35 * std::sin(angle)};
        }
        splitSamples.front().position = a;
        splitSamples.back().position = b;
        if (reverse) std::reverse(splitSamples.begin(), splitSamples.end());
        const auto& start = reverse ? b : a;
        const auto& end = reverse ? a : b;
        assert(smoothSamples(start, end, center, 35, splitSamples.data(), splitSamples.size(), nullptr, repaired, true));
        assert(std::hypot(repaired.front().x-start.x, repaired.front().z-start.z) > 1.9f);
        assert(std::hypot(repaired.back().x-end.x, repaired.back().z-end.z) > 1.9f);
        for (size_t i = 1; i < repaired.size(); ++i)
            assert(std::hypot(repaired[i].x-repaired[i-1].x, repaired[i].z-repaired[i-1].z) > 3.0f);
    }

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
    previewTargetProbe = targetStub;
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
    auto* screenView = reinterpret_cast<ID3D11RenderTargetView*>(uintptr_t(1));
    auto* maskView = reinterpret_cast<ID3D11RenderTargetView*>(uintptr_t(2));
    ID3D11RenderTargetView* targetViews[D3D11_SIMULTANEOUS_RENDER_TARGET_COUNT]{};
    assert(!onlyScreenTarget(targetViews, screenView));
    targetViews[0] = maskView;
    assert(!onlyScreenTarget(targetViews, screenView));
    targetViews[0] = screenView;
    assert(onlyScreenTarget(targetViews, screenView));
    assert(!onlyScreenTarget(targetViews, nullptr));
    targetViews[1] = maskView;
    assert(!onlyScreenTarget(targetViews, screenView));
    assert(!previewTargetsScreen()); // No engine/context binding must fail closed.

    // The terrain-mask pass can be the first EndDraw after a failed placement.
    // It must neither receive preview pixels nor consume this frame's preview.
    screenTarget = false;
    publishPreview(ring, {45,2,20});
    endPanelDraw(nullptr);
    assert(panelCalls == 1 && lineCalls == 0);
    screenTarget = true;
    endPanelDraw(nullptr);
    assert(panelCalls == 2 && lineCalls > 300);
    const auto once = lineCalls;
    endPanelDraw(nullptr);
    assert(panelCalls == 3 && lineCalls == once);
    altHeld = false;
    publishPreview(ring, {45,2,20});
    endPanelDraw(nullptr);
    assert(panelCalls == 4 && lineCalls == once);
    altHeld = true;
    publishPreview(ring, {45,2,20});
    targetAfterFlush = 0;
    endPanelDraw(nullptr);
    assert(lineCalls == once); // Check the actual target AFTER the native flush.
    targetAfterFlush = 1;
    endPanelDraw(nullptr);
    assert(lineCalls > once); // A later screen pass can still render the preview.
    targetAfterFlush = -1;
    altHeld = false;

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
        assert(state.network == Network::Rail && state.radius == 150 && preview.ring.halfWidth == 1.5f);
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
    assert(state.network == Network::Road && state.radius == 40 && preview.ring.halfWidth == 3.5f);
    state.wheelSteps = 1;
    roadTool(controllerMemory.data(), 1, 0);
    railTool(controllerMemory.data(), 1, 0);
    assert(state.network == Network::Rail && state.radius == 50);
    roadTool(controllerMemory.data(), 1, 0);
    assert(state.network == Network::Road && state.radius == 42);

    // Each supported pedestrian surface uses its own planner; F4 is restored.
    for (const auto variant : {std::array<int,2>{-1,0}, {0,0}, {1,0}, {2,0}, {1,1}, {2,1}}) {
        setup();
        expectedKind = variant[0]; expectedSurface = variant[1];
        put(controllerMemory.data(), roadPlannerOffset, static_cast<Object>(nullptr));
        put(controllerMemory.data(), railPlannerOffset, static_cast<Object>(nullptr));
        put(controllerMemory.data(), footpathPlannerOffset, manager.data());
        put(controllerMemory.data(), cursorOffset, Point{10,2,20});
        controllerMemory[parallelModeOffset] = 1;
        image[mousePressedRva] = image[mouseHeldRva] = 0;
        altHeld = rHeld = true;
        footpathTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(state.network == Network::Footpath && state.radius == 20 && preview.ring.halfWidth == 1);
        state.wheelSteps = 1;
        footpathTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(state.radius == 22);
        image[mousePressedRva] = image[mouseHeldRva] = 1;
        footpathTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(commits == 4 && removes == 0 && nativeCalls == 0 && rebuilds > 0);
        assert(controllerMemory[parallelModeOffset] == 1);
        assert(read<Object>(active[1], edgeStartOffset) == read<Object>(active.back(), edgeEndOffset));
        footpathTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(commits == 4);
        image[mousePressedRva] = image[mouseHeldRva] = 0;
        altHeld = false;
        footpathTool(controllerMemory.data(), expectedKind, expectedSurface);
        footpathTool(controllerMemory.data(), expectedKind, expectedSurface);
        assert(nativeCalls == 1 && controllerMemory[parallelModeOffset] == 1);
    }
    for (const auto variant : {std::array<int,2>{10,0}, {20,0}, {100,0}, {101,0}, {0,1}, {1,2}}) {
        setup(); altHeld = rHeld = true;
        footpathTool(controllerMemory.data(), variant[0], variant[1]);
        assert(nativeCalls == 1 && commits == 0 && !state.enabled);
    }
    // Failed preflight must also restore the parallel-mode setting.
    setup(); expectedKind = 1; expectedSurface = 0;
    altHeld = rHeld = true; failAfter = 0;
    image[mousePressedRva] = image[mouseHeldRva] = 1;
    footpathTool(controllerMemory.data(), 1, 0);
    assert(commits == 0 && controllerMemory[parallelModeOffset] == 1);
    // Wheel ownership suppresses the parallel input hook only during refresh.
    previousRefresh = [](void*, HWND, void*) { assert(controllerMemory[parallelModeOffset] == 0); };
    axisSlot = nullptr;
    refreshInput(nullptr, nullptr, nullptr);
    assert(controllerMemory[parallelModeOffset] == 1);
    previousRefresh = [](void*, HWND, void*) { assert(controllerMemory[parallelModeOffset] == 1); };
    state.enabled = false;
    refreshInput(nullptr, nullptr, nullptr);
    previousRefresh = nullptr;
    // Independent radii survive switching between all three tools.
    setup();
    altHeld = rHeld = true;
    image[mousePressedRva] = image[mouseHeldRva] = 0;
    put(controllerMemory.data(), roadPlannerOffset, manager.data());
    put(controllerMemory.data(), railPlannerOffset, manager.data());
    footpathTool(controllerMemory.data(), 1, 0);
    state.wheelSteps = 1;
    footpathTool(controllerMemory.data(), 1, 0);
    roadTool(controllerMemory.data(), 1, 0);
    assert(state.radius == 40);
    railTool(controllerMemory.data(), 1, 0);
    assert(state.radius == 150);
    footpathTool(controllerMemory.data(), 1, 0);
    assert(state.radius == 22);
    // Only native prologues and a complete loader absolute jump may be chained.
    std::array<unsigned char, 20> entry{};
    std::memcpy(entry.data(), railToolBytes, sizeof(railToolBytes));
    assert(footpathHookSize(entry.data()) == 20);
    entry.fill(0); entry[0] = 0xff; entry[1] = 0x25;
    uintptr_t destination = reinterpret_cast<uintptr_t>(&nativeToolStub);
    std::memcpy(entry.data() + 6, &destination, sizeof(destination));
    assert(footpathHookSize(entry.data()) == 14);
    entry[2] = 1;
    assert(footpathHookSize(entry.data()) == 0);
    entry.fill(0); entry[0] = 0xff; entry[1] = 0x25;
    assert(footpathHookSize(entry.data()) == 0);

    // EasyRoundabouts starts before ParallelFootpaths. Chain the hook present
    // on the first input frame, and never patch the entry again on later frames.
    std::memcpy(entry.data() + 6, &destination, sizeof(destination));
    std::memcpy(image.data() + footpathToolRva, entry.data(), entry.size());
    api.installInlineHook = deferredHookStub;
    footpathHookAttempted = 0;
    nativeFootpathTool = nullptr;
    previousRefresh = [](void*, HWND, void*) {};
    state.enabled = false;
    refreshInput(nullptr, nullptr, nullptr);
    assert(deferredHookCalls == 1 && nativeFootpathTool == nativeToolStub);
    refreshInput(nullptr, nullptr, nullptr);
    assert(deferredHookCalls == 1);
    api.installInlineHook = nullptr;
    previousRefresh = nullptr;

    // Reject other networks before creating any pedestrian edge, in both directions.
    for (const auto blockedBy : {roadPlannerOffset, railPlannerOffset}) {
        setup(); altHeld = rHeld = true;
        expectedKind = 1; expectedSurface = 0;
        std::array<unsigned char, 0x800> otherPlanner{};
        std::array<unsigned char, 512> foreignEdge{};
        std::array<unsigned char, 20> foreignStart{}, foreignEnd{};
        put(foreignStart.data(), 4, Point{-1000,2,20});
        put(foreignEnd.data(), 4, Point{1000,2,20});
        put(foreignEdge.data(), edgeStartOffset, foreignStart.data());
        put(foreignEdge.data(), edgeEndOffset, foreignEnd.data());
        Object obstruction = foreignEdge.data();
        put(otherPlanner.data(), edgesOffset, EdgeList{&obstruction, &obstruction + 1});
        put(controllerMemory.data(), blockedBy, otherPlanner.data());
        image[mousePressedRva] = image[mouseHeldRva] = 1;
        footpathTool(controllerMemory.data(), 1, 0);
        assert(commits == 0 && removes == 0 && nativeCalls == 0);
        // The same protection applies to road/rail rings crossing footpaths.
        put(controllerMemory.data(), blockedBy, manager.data());
        put(controllerMemory.data(), footpathPlannerOffset, otherPlanner.data());
        state = {};
        if (blockedBy == roadPlannerOffset) roadTool(controllerMemory.data(), 1, 0);
        else railTool(controllerMemory.data(), 1, 0);
        assert(commits == 0 && removes == 0);
        // A network wholly inside the hole may remain; invalid data fails closed.
        Ring clearanceRing;
        clearanceRing.center = {10,2,20}; clearanceRing.radius = 40;
        put(foreignStart.data(), 4, Point{5,2,20});
        put(foreignEnd.data(), 4, Point{15,2,20});
        assert(clearOfOtherNetworks(controllerMemory.data(), manager.data(), clearanceRing));
        put(foreignEdge.data(), edgeStartOffset, static_cast<Object>(nullptr));
        assert(!clearOfOtherNetworks(controllerMemory.data(), manager.data(), clearanceRing));
    }

    // Radius is indexed in fifths of the actual terrain cell, not rounded metres.
    terrainExtent = 20000;
    const float g = gridSpacing(worldMemory.data());
    assert(std::abs(g - 9.765625f) < 0.000001f);
    for (Network network : {Network::Road, Network::Rail, Network::Footpath}) {
        const bool railway = network == Network::Rail;
        ToolState tool;
        tool.radiusTick = network == Network::Footpath ? 10 : railway ? 75 : 20;
        assert(updateRadius(tool, g, network, 0));
        const float first = tool.radius;
        assert(std::abs(first / g - std::round(first / g)) < 0.00001f);
        for (int i = 0; i < 5; ++i) assert(updateRadius(tool, g, network, 1));
        assert(std::abs(tool.radius - first - g) < 0.00001f);
        for (int i = 0; i < 5; ++i) assert(updateRadius(tool, g, network, -1));
        assert(tool.radius == first);
        for (int i = 0; i < 1000; ++i) assert(updateRadius(tool, g, network, 1000));
        assert(tool.radiusTick % 5 == 0 && tool.radius <= (railway ? 500 : 100));
        const auto upper = tool.radius;
        assert(updateRadius(tool, g, network, -1));
        assert(std::abs(upper - tool.radius - g / 5) < 0.00002f);
        assert(updateRadius(tool, g, network, -10000));
        if (network == Network::Footpath) {
            assert(tool.radiusTick == 6 && tool.radius == 1.2f * g);
            Ring smallest;
            assert(makeRing({10,0,20}, tool.radius, nullptr, smallest));
            wchar_t diameter[16]{};
            smallest.gridCell = g;
            diameterLabel(smallest, diameter, std::size(diameter));
            assert(std::wcscmp(diameter, L"2.4") == 0);
            assert(updateRadius(tool, g, network, 1));
            assert(tool.radiusTick == 7);
            assert(updateRadius(tool, g, network, -1) && tool.radiusTick == 6);
        } else {
            assert(tool.radiusTick % 5 == 0 && tool.radius >= (railway ? 50 : 15));
        }
    }
    ToolState invalidScale;
    assert(!updateRadius(invalidScale, 0, Network::Road, 1));
    assert(!updateRadius(invalidScale, NAN, Network::Road, 1));
    assert(!updateRadius(invalidScale, g, Network::Road, NAN));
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
    renderCamera = cameraStub; cameraPosition = cameraPositionStub;
    cameraLookAt = cameraLookAtStub; cameraUp = cameraUpStub;
    const Point labelAnchor{10, 2.8f, 20};
    std::vector<Point> reference;
    for (float pitch : {0.0f, 0.6f, 1.5f}) {
        for (float yaw : {0.0f, 1.57079632679f, 3.14159265359f, 4.71238898038f}) {
            const Point expectedRight{std::cos(yaw), 0, std::sin(yaw)};
            const Point expectedUp{-std::sin(yaw)*std::sin(pitch), std::cos(pitch), std::cos(yaw)*std::sin(pitch)};
            viewLookAt = {10,2,20};
            // Independent physical camera positions, not a synthetic billboard matrix.
            viewPosition = {viewLookAt.x + 100*std::sin(yaw)*std::cos(pitch),
                            viewLookAt.y + 100*std::sin(pitch),
                            viewLookAt.z - 100*std::cos(yaw)*std::cos(pitch)};
            viewUpHint = {0,1,0};
            LabelBasis basis;
            assert(cameraBasis(viewPosition, viewLookAt, viewUpHint, basis));
            assert(samePoint(basis.right, expectedRight, 0.00001f));
            assert(samePoint(basis.up, expectedUp, 0.00001f));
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
    assert(cameraReads == 12 && vectorReads == 36);
    LabelBasis basis;
    assert(!cameraBasis({0,0,0}, {0,0,0}, {0,1,0}, basis));
    assert(!cameraBasis({0,0,0}, {0,1,0}, {0,1,0}, basis));
    assert(!cameraBasis({NAN,0,0}, {0,0,1}, {0,1,0}, basis));

    // Building checks run before any route commits, for every extant fragment.
    expectedKind = 2; expectedSurface = 3;
    setup();
    assert(makeRing({10,2,20}, 35, nullptr, ring));
    const auto buildingBox = [&](Point low, Point high) {
        mockTypeCount = 1; mockFragmentCounts[0] = 1;
        put(mockFragments[0].data(), 0x20, low); put(mockFragments[0].data(), 0x2c, high);
        put(mockBuildingTypes[0].data(), 0x58, mockBuildingModels[0].data());
        put(mockBuildingModels[0].data(), 0x74, low); put(mockBuildingModels[0].data(), 0x80, high);
    };
    buildingBox({44,0,18}, {46,20,22});
    assert(!placeRing(manager.data(), ring, center, 2, 3));
    assert(commits == 0 && removes == 0 && active.size() == 1);
    setup(); buildingBox({9,0,19}, {11,20,21});
    assert(placeRing(manager.data(), ring, center, 2, 3) && commits == 4);
    setup(); buildingBox({100,0,100}, {120,20,120});
    assert(clearOfBuildings(ring));
    setup(); buildingBox({44.999f,0,20.3f}, {45.001f,20,20.5f});
    assert(!clearOfBuildings(ring)); // thin obstacle between route samples
    setup(); buildingBox({48,0,19.9f}, {48.1f,20,20.1f});
    assert(!clearOfBuildings(ring)); // clips the road width, not its centerline
    ring.halfWidth = 1.5f;
    assert(clearOfBuildings(ring));
    ring.halfWidth = 3.5f;
    setup(); buildingBox({44,0,18}, {46,20,22});
    mockFragments[0][0x54] = 1;
    assert(clearOfBuildings(ring)); // removed instance
    mockFragments[0][0x54] = 0; mockBuildingTypes[0][0x2324] = 1;
    assert(clearOfBuildings(ring)); // native non-collidable type
    mockBuildingTypes[0][0x2324] = 0; mockFragmentCounts[0] = -1;
    assert(!clearOfBuildings(ring));
    setup(); buildingBox({46,0,18}, {44,20,22});
    assert(!clearOfBuildings(ring)); // corrupt bounds fail closed
    setup(); buildingBox({13.9f,0,23.9f}, {86.1f,20,96.1f});
    put(mockFragments[0].data(), 0x10, Point{50,0,60});
    put(mockBuildingModels[0].data(), 0x74, Point{-50,0,-1});
    put(mockBuildingModels[0].data(), 0x80, Point{50,20,1});
    std::array<float,16> inverseYaw{};
    const float diagonal = std::sqrt(0.5f);
    inverseYaw[0] = inverseYaw[2] = inverseYaw[10] = diagonal;
    inverseYaw[8] = -diagonal; inverseYaw[5] = inverseYaw[15] = 1;
    put(worldMemory.data(), 0x94 + 0xa8, inverseYaw);
    mockFragments[0][0x1c] = 1;
    assert(boxCrossesRing(read<Point>(mockFragments[0].data(),0x20), read<Point>(mockFragments[0].data(),0x2c), ring));
    assert(clearOfBuildings(ring)); // Empty AABB corner beside a long, rotated building.
    put(mockFragments[0].data(), 0x10, Point{30,0,40});
    put(mockFragments[0].data(), 0x20, Point{-6.1f,0,3.9f});
    put(mockFragments[0].data(), 0x2c, Point{66.1f,20,76.1f});
    assert(!clearOfBuildings(ring)); // The rotated footprint really crosses the ring.
    setup(); buildingBox({44,0,18}, {46,20,22});
    put(mockBuildingModels[0].data(), 0x74, Point{44,0,-22});
    put(mockBuildingModels[0].data(), 0x80, Point{46,20,-18});
    mockBuildingTypes[0][0x45f] = 1;
    assert(!clearOfBuildings(ring)); // Mirrored model Z bounds use native orientation.
    setup(); buildingBox({44,0,18}, {46,20,22});
    put(mockBuildingModels[0].data(), 0x74, Point{0,0,0});
    put(mockBuildingModels[0].data(), 0x80, Point{1,20,1});
    assert(clearOfBuildings(ring));
    put(mockBuildingTypes[0].data(), 0xa0, mockBuildingModels[1].data());
    put(mockBuildingModels[1].data(), 0x74, Point{44,0,18});
    put(mockBuildingModels[1].data(), 0x80, Point{46,20,22});
    assert(!clearOfBuildings(ring)); // Preserve the native secondary model collision.
    put(mockBuildingTypes[0].data(), 0x58, static_cast<Object>(nullptr));
    assert(!clearOfBuildings(ring)); // Missing collision data still rejects placement.

    setup(); buildingFragment = nullptr;
    assert(!placeRing(manager.data(), ring, center, 2, 3) && commits == 0);
    buildingFragment = fragmentStub;

    // Fit only circular geometry; keep all live trajectory bytes unchanged.
    setup();
    std::array<unsigned char,512> visualEdge{};
    std::array<unsigned char,64> visualStart{},visualEnd{};
    std::array<Sample,8> visualSamples{};
    const auto circlePoint=[](double angle) {
        return Point{float(-4450+19.53125*std::cos(angle)),11.6f,float(3370+19.53125*std::sin(angle))};
    };
    put(visualStart.data(),4,circlePoint(0));
    put(visualEnd.data(),4,circlePoint(1.35));
    put(visualEdge.data(),edgeStartOffset,visualStart.data());
    put(visualEdge.data(),edgeEndOffset,visualEnd.data());
    put(visualEdge.data(),8,visualSamples.data());
    put(visualEdge.data(),0x10,visualSamples.data()+visualSamples.size());
    for(size_t i=0;i<visualSamples.size();++i)visualSamples[i].position=circlePoint(.15*(i+1));
    const auto trajectoryBefore=visualSamples;
    CircularSupport circle;
    assert(circularSupport(visualEdge.data(),visualSamples[2].position,circle));
    assert(std::hypot(circle.x+4450,circle.z-3370)<.01);
    assert(std::abs(circle.radius-19.53125)<.01);
    assert(std::memcmp(visualSamples.data(),trajectoryBefore.data(),sizeof(visualSamples))==0);
    visualSamples[4].position.x+=.2f;
    assert(!circularSupport(visualEdge.data(),visualSamples[2].position,circle));
    for(size_t i=0;i<visualSamples.size();++i)visualSamples[i].position={float(i+1),2,0};
    put(visualStart.data(),4,Point{0,2,0});put(visualEnd.data(),4,Point{9,2,0});
    assert(!circularSupport(visualEdge.data(),visualSamples[2].position,circle));

    // Reproduce the logged short departure: preserve the actual ring arc to
    // its node and then the 5.2 m straight arm, rather than fitting a shortcut.
    for(size_t i=0;i<visualSamples.size();++i)visualSamples[i].position=circlePoint(.15*(i+1));
    put(visualStart.data(),4,circlePoint(0));put(visualEnd.data(),4,circlePoint(1.35));
    std::array<unsigned char,512> shortExit{};
    std::array<unsigned char,64> exitEnd{};
    std::array<Sample,2> shortSamples{};
    const Point junction=circlePoint(1.35);
    const Point endpoint{float(junction.x+5.2*std::cos(1.35)),junction.y,float(junction.z+5.2*std::sin(1.35))};
    const Point midpoint{(junction.x+endpoint.x)*.5f,junction.y,(junction.z+endpoint.z)*.5f};
    put(exitEnd.data(),4,endpoint);
    put(shortExit.data(),edgeStartOffset,visualEnd.data());put(shortExit.data(),edgeEndOffset,exitEnd.data());
    for(size_t i=0;i<2;++i)shortSamples[i].position={junction.x+(endpoint.x-junction.x)*float(i+1)/3,
        junction.y,junction.z+(endpoint.z-junction.z)*float(i+1)/3};
    put(shortExit.data(),8,shortSamples.data());put(shortExit.data(),0x10,shortSamples.data()+2);
    std::array<unsigned char,512> returnEdge{};
    std::array<Sample,35> returnSamples{};
    std::array<Object,3> visualNeighbors{visualEdge.data(),shortExit.data(),returnEdge.data()};
    put(visualEnd.data(),0x28,visualNeighbors.data());put(visualEnd.data(),0x30,visualNeighbors.data()+2);
    JunctionPath path;
    // A circular open arc is not a ring and must pass through unchanged.
    assert(!junctionPath(visualEdge.data(),visualSamples[5].position,visualSamples[4].position,midpoint,endpoint,path));
    static std::array<const Point*,4> expectedSupports;
    expectedSupports={&visualSamples[5].position,&visualSamples[4].position,&midpoint,&endpoint};
    nativeCenterCurve=visualCenterFallback;
    nativeJunctionPolygon=[](Object,Object,const Point* a,const Point* aNext,uintptr_t unusedA,
                            const Point* b,const Point* bNext,uintptr_t unusedB,float width) {
        assert(a==expectedSupports[0] && aNext==expectedSupports[1]);
        assert(b==expectedSupports[2] && bNext==expectedSupports[3]);
        assert(unusedA==11 && unusedB==22 && width==-4.6f && !activeJunctionPath);
    };
    junctionPolygon(nullptr,visualEdge.data(),expectedSupports[0],expectedSupports[1],11,
                    expectedSupports[2],expectedSupports[3],22,-4.6f);
    // Close the road with a real circular return edge, through actual nodes.
    put(returnEdge.data(),edgeStartOffset,visualEnd.data());put(returnEdge.data(),edgeEndOffset,visualStart.data());
    for(size_t i=0;i<returnSamples.size();++i)
        returnSamples[i].position=circlePoint(1.35+(6.283185307179586-1.35)*double(i+1)/(returnSamples.size()+1));
    put(returnEdge.data(),8,returnSamples.data());put(returnEdge.data(),0x10,returnSamples.data()+returnSamples.size());
    std::array<Object,2> startNeighbors{visualEdge.data(),returnEdge.data()};
    put(visualStart.data(),0x28,startNeighbors.data());put(visualStart.data(),0x30,startNeighbors.data()+2);
    put(visualEnd.data(),0x30,visualNeighbors.data()+3);
    assert(junctionPath(visualEdge.data(),visualSamples[5].position,visualSamples[4].position,midpoint,endpoint,path));
    assert(path.a.curved && !path.b.curved && path.a.node==visualEnd.data());
    assert(path.a.node==path.b.node);
    put(returnEdge.data(),0x120,101); // Bridge/elevated network is excluded.
    assert(!closedCircularRoad(path.a));
    put(returnEdge.data(),0x120,0);
    assert(closedCircularRoad(path.a));
    returnSamples[15].position.x+=1;
    assert(!closedCircularRoad(path.a));
    returnSamples[15].position=circlePoint(1.35+(6.283185307179586-1.35)*16/(returnSamples.size()+1));
    assert(closedCircularRoad(path.a));
    const auto beforeRing=visualSamples;
    const auto beforeExit=shortSamples;
    std::array<unsigned char,0x40> curveMemory{};
    nativeCurveStart=visualCurveStart;nativeCurveLine=visualCurveLine;nativeCurveArc=visualCurveArc;
    nativeCenterCurve=visualCenterFallback;
    activeJunctionPath=&path;
    assert(centerCurve(nullptr,curveMemory.data(),nullptr,nullptr,1));
    activeJunctionPath=nullptr;
    assert(visualPieces.size()==2 && visualPieces[0].arc && !visualPieces[1].arc);
    assert(!visualPieces[0].positive && centerFallbacks==0);
    const auto& arc=visualPieces[0];
    assert(std::hypot(arc.to.x-junction.x,arc.to.z-junction.z)<.001);
    const double startAngle=std::atan2(arc.from.z-arc.center.z,arc.from.x-arc.center.x);
    const double endAngle=std::atan2(arc.to.z-arc.center.z,arc.to.x-arc.center.x);
    const double r=std::hypot(arc.from.x-arc.center.x,arc.from.z-arc.center.z);
    for(int i=0;i<=20;++i) {
        const double t=startAngle+(endAngle-startAngle)*i/20;
        const double x=arc.center.x+r*std::cos(t),z=arc.center.z+r*std::sin(t);
        assert(std::abs(std::hypot(x+4450,z-3370)-19.53125)<.01);
    }
    assert(std::hypot(visualPieces[1].to.x-midpoint.x,visualPieces[1].to.z-midpoint.z)<.001);
    assert(std::memcmp(visualSamples.data(),beforeRing.data(),sizeof(visualSamples))==0);
    assert(std::memcmp(shortSamples.data(),beforeExit.data(),sizeof(shortSamples))==0);
    assert(!centerCurve(nullptr,curveMemory.data(),nullptr,nullptr,1) && centerFallbacks==1);
    // Empty but reserved native storage must not be overwritten by a constructor.
    path.consumed=false;activeJunctionPath=&path;
    put(curveMemory.data(),0x20,uintptr_t(16));put(curveMemory.data(),0x28,uintptr_t(16));
    put(curveMemory.data(),0x30,uintptr_t(32));
    assert(!centerCurve(nullptr,curveMemory.data(),nullptr,nullptr,1) && centerFallbacks==2);
    assert(!path.consumed && read<uintptr_t>(curveMemory.data(),0x20)==16);
    activeJunctionPath=nullptr;
    // Wrong support orientation must not attach an unrelated arm to the node.
    assert(!junctionPath(visualEdge.data(),visualSamples[5].position,visualSamples[4].position,midpoint,junction,path));

    std::puts("Closed-ring visual geometry, open-arc passthrough, topology changes, reserved-storage protection and existing roundabout smoke checks passed.");
}
