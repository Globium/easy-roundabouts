// Build the private visual junction curve along a verified closed ring.
// Shared road samples and the vehicle trajectory remain owned by the game.
bool supportsGroundRoad(int kind);
constexpr size_t junctionPolygonRva = 0x5749f0;
constexpr unsigned char junctionPolygonBytes[] = {
    0x48,0x8b,0xc4,0x48,0x89,0x50,0x10,0x48,0x89,0x48,0x08,0x55,0x53,0x56
};
using JunctionPolygon = void (*)(Object, Object, const Point*, const Point*, uintptr_t,
                                 const Point*, const Point*, uintptr_t, float);
JunctionPolygon nativeJunctionPolygon = nullptr;

struct CircularSupport { double x=0, z=0, radius=0; };

bool circularSupport(Object edge, const Point& anchor, CircularSupport& circle) {
    if (!edge || !host->readablePtr(edge,0x130) || read<int>(edge,0x12c)!=0 ||
        !supportsGroundRoad(read<int>(edge,0x120))) return false;
    Point start,end;
    if (!pointOf(read<Object>(edge,edgeStartOffset),start) ||
        !pointOf(read<Object>(edge,edgeEndOffset),end)) return false;
    const auto a=read<uintptr_t>(edge,8),b=read<uintptr_t>(edge,0x10);
    if (!a || b<a || (b-a)%sizeof(Sample) || b-a<4*sizeof(Sample) || b-a>8192*sizeof(Sample) ||
        !host->readablePtr(reinterpret_cast<void*>(a),b-a)) return false;
    const auto* samples=reinterpret_cast<const Sample*>(a);
    const size_t count=(b-a)/sizeof(Sample);
    bool matched=false;
    for (size_t i=0;i<count;++i) {
        const auto& p=samples[i].position;
        if (!std::isfinite(p.x) || !std::isfinite(p.z)) return false;
        if (std::hypot(double(p.x)-anchor.x,double(p.z)-anchor.z)<0.002) matched=true;
    }
    if (!matched) return false;
    // Translate before fitting to retain precision far from the map origin.
    const auto& middle=samples[count/2].position;
    const double ax=double(middle.x)-start.x,az=double(middle.z)-start.z;
    const double bx=double(end.x)-start.x,bz=double(end.z)-start.z;
    const double det=2*(ax*bz-az*bx);
    if (std::abs(det)<0.01) return false;
    const double aa=ax*ax+az*az,bb=bx*bx+bz*bz;
    const double cx=(aa*bz-bb*az)/det,cz=(ax*bb-bx*aa)/det;
    circle={double(start.x)+cx,double(start.z)+cz,std::hypot(cx,cz)};
    if (!std::isfinite(circle.radius) || circle.radius<5 || circle.radius>2000) return false;
    for (size_t i=0;i<count;++i) {
        const auto& p=samples[i].position;
        if (std::abs(std::hypot(double(p.x)-circle.x,double(p.z)-circle.z)-circle.radius)>0.01)
            return false;
    }
    return true;
}

struct JunctionArm {
    Object edge=nullptr,node=nullptr;
    Point anchor{},junction{};
    CircularSupport circle{};
    bool curved=false;
};
struct JunctionPath { JunctionArm a{},b{}; bool consumed=false; };
thread_local JunctionPath* activeJunctionPath=nullptr;
struct CurvePoint { double x,z; };
using CenterCurve = bool (*)(Object,Object,const double*,const double*,int);
using CurveEmpty = Object (*)(Object);
using CurveStart = Object (*)(Object,const CurvePoint*);
using CurveDestroy = void (*)(Object);
using CurveLine = bool (*)(Object,const CurvePoint*,double);
using CurveArc = bool (*)(Object,const CurvePoint*,const CurvePoint*,bool,double);
CenterCurve nativeCenterCurve=nullptr;
CurveEmpty nativeCurveEmpty=nullptr;
CurveStart nativeCurveStart=nullptr;
CurveDestroy nativeCurveDestroy=nullptr;
CurveLine nativeCurveLine=nullptr;
CurveArc nativeCurveArc=nullptr;

bool matchJunctionArm(Object edge,Object node,const Point& anchor,const Point& away,JunctionArm& arm) {
    if (!edge || !host->readablePtr(edge,0x130) || read<int>(edge,0x12c)!=0 ||
        !supportsGroundRoad(read<int>(edge,0x120))) return false;
    const auto start=read<Object>(edge,edgeStartOffset),end=read<Object>(edge,edgeEndOffset);
    if (node!=start && node!=end) return false;
    Point p,q;
    if (!pointOf(start,p) || !pointOf(end,q)) return false;
    const auto a=read<uintptr_t>(edge,8),b=read<uintptr_t>(edge,0x10);
    if (b<a || (b-a)%sizeof(Sample) || b-a>8192*sizeof(Sample) ||
        (a!=b && !host->readablePtr(reinterpret_cast<void*>(a),b-a))) return false;
    const auto* samples=reinterpret_cast<const Sample*>(a);
    const size_t count=(b-a)/sizeof(Sample);
    Point expectedAnchor,expectedAway;
    if (count>3) {
        expectedAnchor=samples[node==start ? 2 : count-3].position;
        expectedAway=samples[node==start ? 3 : count-4].position;
    } else if (count==3) {
        expectedAnchor=samples[1].position;
        expectedAway=samples[node==start ? 2 : 0].position;
    } else {
        expectedAnchor={(p.x+q.x)*.5f,(p.y+q.y)*.5f,(p.z+q.z)*.5f};
        expectedAway=node==start ? q : p;
    }
    const auto close=[](const Point& x,const Point& y) {
        return std::hypot(double(x.x)-y.x,double(x.z)-y.z)<.01;
    };
    if (!close(anchor,expectedAnchor) || !close(away,expectedAway)) return false;
    arm={edge,node,anchor,node==start ? p : q,{},false};
    arm.curved=circularSupport(edge,anchor,arm.circle);
    if (arm.curved) return true;
    // Only use a straight arm when every actual road sample lies on it.
    // Curved noncircular roads retain the native junction calculation.
    const double dx=double(q.x)-p.x,dz=double(q.z)-p.z,length=std::hypot(dx,dz);
    if (length<.01) return false;
    for (size_t i=0;i<count;++i) {
        const auto& s=samples[i].position;
        if (!std::isfinite(s.x) || !std::isfinite(s.z) ||
            std::abs((s.x-p.x)*dz-(s.z-p.z)*dx)/length>.01) return false;
        const double projection=((s.x-p.x)*dx+(s.z-p.z)*dz)/(length*length);
        if (projection<-.001 || projection>1.001) return false;
    }
    return true;
}

bool edgeCircleTravel(Object edge,Object from,const CircularSupport& circle,Object& to,double& travel,size_t& budget) {
    if (!edge || !host->readablePtr(edge,0x130) || read<int>(edge,0x12c)!=0 ||
        !supportsGroundRoad(read<int>(edge,0x120))) return false;
    const auto start=read<Object>(edge,edgeStartOffset),end=read<Object>(edge,edgeEndOffset);
    if (from!=start && from!=end) return false;
    to=from==start ? end : start;
    Point first,last;
    if (!pointOf(from,first) || !pointOf(to,last)) return false;
    const auto a=read<uintptr_t>(edge,8),b=read<uintptr_t>(edge,0x10);
    if (b<a || (b-a)%sizeof(Sample) || b-a>8192*sizeof(Sample) ||
        (a!=b && !host->readablePtr(reinterpret_cast<void*>(a),b-a))) return false;
    const size_t count=(b-a)/sizeof(Sample);
    if (budget<count+2) {budget=0;return false;}
    budget-=count+2;
    const auto onCircle=[&](const Point& p) {
        return std::isfinite(p.x) && std::isfinite(p.z) &&
            std::abs(std::hypot(double(p.x)-circle.x,double(p.z)-circle.z)-circle.radius)<.02;
    };
    if (!onCircle(first) || !onCircle(last)) return false;
    const auto* samples=reinterpret_cast<const Sample*>(a);
    const auto angle=[&](const Point& p){return std::atan2(double(p.z)-circle.z,double(p.x)-circle.x);};
    double previous=angle(first);travel=0;
    const auto advance=[&](const Point& p) {
        if (!onCircle(p)) return false;
        const double next=angle(p),step=std::remainder(next-previous,6.283185307179586);
        if (std::abs(step)>.75 || travel*step<-.00001) return false;
        travel+=step;previous=next;return true;
    };
    for (size_t i=0;i<count;++i)
        if (!advance(samples[from==start ? i : count-1-i].position)) return false;
    return advance(last) && std::abs(travel)>.00001;
}

bool closedCircularRoad(const JunctionArm& arm) {
    if (!arm.curved) return false;
    auto* from=arm.node;
    auto* edge=arm.edge;
    double total=0;
    size_t budget=65536;
    // Re-read topology on each rebuild: do not retain node pointers across
    // splits, removals or save loads. Bound both topology and sample work.
    for (size_t visited=0;visited<512 && budget;++visited) {
        Object to=nullptr;double travel=0;
        if (!edgeCircleTravel(edge,from,arm.circle,to,travel,budget) || total*travel<0) return false;
        total+=travel;
        if (to==arm.node) return visited>0 && std::abs(std::abs(total)-6.283185307179586)<.01;
        if (std::abs(total)>6.293185307179586 || !host->readablePtr(to,0x38)) return false;
        const auto a=read<uintptr_t>(to,0x28),b=read<uintptr_t>(to,0x30);
        if (b<a || (b-a)%sizeof(Object) || b-a>32*sizeof(Object) ||
            (a!=b && !host->readablePtr(reinterpret_cast<void*>(a),b-a))) return false;
        Object continuation=nullptr;
        for (auto p=a;p<b;p+=sizeof(Object)) {
            Object candidate;std::memcpy(&candidate,reinterpret_cast<void*>(p),sizeof(candidate));
            if (candidate==edge) continue;
            Object next=nullptr;double turn=0;
            if (!edgeCircleTravel(candidate,to,arm.circle,next,turn,budget) || turn*total<=0) continue;
            if (continuation) return false; // Ambiguous geometry: preserve native behavior.
            continuation=candidate;
        }
        if (!continuation) return false;
        from=to;edge=continuation;
    }
    return false;
}

bool junctionPath(Object edge,const Point& a,const Point& aNext,const Point& b,const Point& bNext,JunctionPath& path) {
    for (size_t field:{edgeStartOffset,edgeEndOffset}) {
        auto* node=read<Object>(edge,field);
        if (!node || !host->readablePtr(node,0x38) || !matchJunctionArm(edge,node,a,aNext,path.a)) continue;
        const auto first=read<uintptr_t>(node,0x28),last=read<uintptr_t>(node,0x30);
        if (last<first || (last-first)%sizeof(Object) || last-first>32*sizeof(Object) ||
            (last!=first && !host->readablePtr(reinterpret_cast<void*>(first),last-first))) continue;
        for (auto p=first;p<last;p+=sizeof(Object)) {
            Object other;std::memcpy(&other,reinterpret_cast<void*>(p),sizeof(other));
            if (other!=edge && matchJunctionArm(other,node,b,bNext,path.b) && (path.a.curved || path.b.curved))
                return closedCircularRoad(path.a.curved ? path.a : path.b);
        }
    }
    return false;
}

bool appendJunctionArm(Object curve,const JunctionArm& arm,bool towardNode) {
    const Point from=towardNode ? arm.anchor : arm.junction;
    const Point to=towardNode ? arm.junction : arm.anchor;
    const CurvePoint target{to.x,to.z};
    if (std::hypot(double(to.x)-from.x,double(to.z)-from.z)<.0001) return true;
    if (!arm.curved) return nativeCurveLine(curve,&target,.00001);
    const CurvePoint center{arm.circle.x,arm.circle.z};
    const double ax=double(from.x)-center.x,az=double(from.z)-center.z;
    const double bx=double(to.x)-center.x,bz=double(to.z)-center.z;
    const double turn=std::atan2(ax*bz-az*bx,ax*bx+az*bz);
    if (std::abs(turn)<.00001 || std::abs(turn)>1.5) return false;
    // The native angle helper signs its angle with (az*bx - ax*bz), the
    // opposite of atan2(cross,dot) above. Select its short-arc branch.
    return nativeCurveArc(curve,&center,&target,turn<0,.00001);
}

bool centerCurve(Object settings,Object curve,const double* a,const double* b,int mode) {
    auto* path=activeJunctionPath;
    if (!path || path->consumed || mode!=1 || !curve ||
        !host->readablePtr(curve,0x40) || read<uintptr_t>(curve,0x20) ||
        read<uintptr_t>(curve,0x28) || read<uintptr_t>(curve,0x30))
        return nativeCenterCurve(settings,curve,a,b,mode);
    path->consumed=true;
    const CurvePoint start{path->a.anchor.x,path->a.anchor.z};
    // The native caller has already constructed an empty curve. Its own
    // constructors/appenders retain allocation ownership inside the game.
    nativeCurveStart(curve,&start);
    if (appendJunctionArm(curve,path->a,true) && appendJunctionArm(curve,path->b,false)) {
        return true;
    }
    nativeCurveDestroy(curve);
    nativeCurveEmpty(curve);
    return nativeCenterCurve(settings,curve,a,b,mode);
}

void junctionPolygon(Object planner,Object edge,const Point* a,const Point* aNext,uintptr_t unusedA,
                     const Point* b,const Point* bNext,uintptr_t unusedB,float width) {
    JunctionPath path;
    if (nativeCenterCurve && edge && host->readablePtr(edge,0x130) && a && aNext && b && bNext &&
        junctionPath(edge,*a,*aNext,*b,*bNext,path)) {
        auto* previous=activeJunctionPath;
        activeJunctionPath=&path;
        nativeJunctionPolygon(planner,edge,a,aNext,unusedA,b,bNext,unusedB,width);
        activeJunctionPath=previous;
        return;
    }
    nativeJunctionPolygon(planner,edge,a,aNext,unusedA,b,bNext,unusedB,width);
}

void installJunctionGeometry() {
    if (std::memcmp(host->exeBase+junctionPolygonRva,junctionPolygonBytes,sizeof(junctionPolygonBytes))) {
        host->log("[Easy Roundabouts] Ring junction rendering unavailable: native signature mismatch.");
        return;
    }
    struct FunctionSignature {size_t rva;unsigned char bytes[10];};
    constexpr FunctionSignature curveFunctions[]={
        {0x2a300,{0x48,0x89,0x4c,0x24,0x08,0x53,0x48,0x83,0xec,0x40}},
        {0x2a3a0,{0x48,0x89,0x4c,0x24,0x08,0x57,0x48,0x83,0xec,0x40}},
        {0x2a450,{0x48,0x89,0x5c,0x24,0x08,0x48,0x89,0x74,0x24,0x10}},
        {0x344a0,{0x48,0x89,0x5c,0x24,0x10,0x48,0x89,0x74,0x24,0x18}},
        {0x34570,{0x48,0x89,0x5c,0x24,0x08,0x48,0x89,0x6c,0x24,0x10}}
    };
    bool compatible=true;
    for (const auto& fn:curveFunctions)
        compatible=compatible && std::memcmp(host->exeBase+fn.rva,fn.bytes,sizeof(fn.bytes))==0;
    constexpr unsigned char centerBytes[]={0x48,0x8b,0xc4,0x55,0x41,0x54,0x41,0x55,0x41,0x56,0x41,0x57,0x48,0x8d,0x68,0x88};
    void* original=nullptr;
    if (compatible && std::memcmp(host->exeBase+0x313e0,centerBytes,sizeof(centerBytes))==0 &&
        host->installInlineHook(host->exeBase+0x313e0,reinterpret_cast<void*>(&centerCurve),&original,
                                centerBytes,sizeof(centerBytes),"EasyRoundabouts.JunctionPath")) {
        nativeCenterCurve=reinterpret_cast<CenterCurve>(original);
        nativeCurveEmpty=reinterpret_cast<CurveEmpty>(host->exeBase+0x2a300);
        nativeCurveStart=reinterpret_cast<CurveStart>(host->exeBase+0x2a3a0);
        nativeCurveDestroy=reinterpret_cast<CurveDestroy>(host->exeBase+0x2a450);
        nativeCurveLine=reinterpret_cast<CurveLine>(host->exeBase+0x344a0);
        nativeCurveArc=reinterpret_cast<CurveArc>(host->exeBase+0x34570);
    }
    if (!nativeCenterCurve) {
        host->log("[Easy Roundabouts] Ring junction rendering unavailable: curve API check or hook failed.");
        return;
    }
    original=nullptr;
    if (host->installInlineHook(host->exeBase+junctionPolygonRva,reinterpret_cast<void*>(&junctionPolygon),
                               &original,junctionPolygonBytes,sizeof(junctionPolygonBytes),"EasyRoundabouts.JunctionGeometry")) {
        nativeJunctionPolygon=reinterpret_cast<JunctionPolygon>(original);
        host->log("[Easy Roundabouts] Closed-ring junction rendering enabled; vehicle geometry unchanged.");
    } else host->log("[Easy Roundabouts] Ring junction rendering unavailable: polygon hook failed.");
}
