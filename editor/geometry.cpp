// Freestanding C++20. The host reserves linear memory above __heap_base.
// All pointers below refer to one synchronous call. Distances are mm.
using U = unsigned;
struct V {
    double x, y, z;
    V operator+(V b) const { return {x+b.x,y+b.y,z+b.z}; }
    V operator-(V b) const { return {x-b.x,y-b.y,z-b.z}; }
    V operator*(double k) const { return {x*k,y*k,z*k}; }
    double dot(V b) const { return x*b.x+y*b.y+z*b.z; }
    V cross(V b) const { return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x}; }
};
struct Face { U i[3]; };
struct Edge { U lo, hi, count, direction; };

// Shift to the first vertex for stability on parts far from their local origin.
// Require two opposite traversals per edge before reporting volume and centroid.
extern "C" int measure(const V* v,U nv,const Face* faces,U nf,Edge* table,U capacity,double* out) {
    if (!nv || !nf || capacity/3 < nf || (capacity & (capacity-1))) return 0;
    for (U i=0;i<capacity;i++) table[i].count=0;
    V sum{};
    double total=0;
    for (U f=0;f<nf;f++) {
        const auto& idx=faces[f].i;
        for (U j=0;j<3;j++) {
            U a=idx[j],b=idx[(j+1)%3];
            if (a>=nv || b>=nv || a==b) return 0;
            U lo=a<b?a:b, hi=a<b?b:a;
            U h=(lo*2654435761u ^ hi*2246822519u)&(capacity-1);
            while (table[h].count && (table[h].lo!=lo || table[h].hi!=hi))
                h=(h+1)&(capacity-1);
            auto& edge=table[h];
            if (!edge.count) edge={lo,hi,1,a};
            else if (++edge.count!=2 || edge.direction==a) return 0;
        }
        V a=v[idx[0]]-v[0],b=v[idx[1]]-v[0],c=v[idx[2]]-v[0];
        V normal=(b-a).cross(c-a);
        if (!(normal.dot(normal)>0)) return 0;
        double d=a.dot(b.cross(c));
        total+=d;
        sum=sum+(a+b+c)*d;
    }
    for (U k=0;k<capacity;k++) if (table[k].count==1) return 0;
    if (!total || !__builtin_isfinite(total)) return 0;
    V cg=v[0]+sum*(0.25/total);
    out[0]=__builtin_fabs(total)/6;
    out[1]=cg.x; out[2]=cg.y; out[3]=cg.z;
    return 1;
}

// Orthographic software rasterizer. A matching ID buffer selects the visible
// triangle even where different components overlap.
static double smaller(double a,double b){return a<b?a:b;}
static double larger(double a,double b){return a>b?a:b;}
static int clamp(double x,int limit) {
    return x<=0 ? 0 : x>=limit ? limit : int(x);
}
static U channel(U v,double f) {return clamp((v&255)*f,255);}
extern "C" void render(U* rgba,float* depth,U* ids,int w,int h,const V* vs,const U* colors,U count) {
    for (U k=0;k<count;k++) {
        V a=vs[3*k],b=vs[3*k+1],c=vs[3*k+2];
        V u=b-a,v=c-a,n=u.cross(v);
        if (__builtin_fabs(n.z)<1e-9) continue;
        int x0=clamp(smaller(a.x,smaller(b.x,c.x)),w);
        int x1=clamp(larger(a.x,larger(b.x,c.x))+1,w);
        int y0=clamp(smaller(a.y,smaller(b.y,c.y)),h);
        int y1=clamp(larger(a.y,larger(b.y,c.y))+1,h);
        double light=0.52+0.57*__builtin_fabs(n.dot({-.34,-.50,.79}))/__builtin_sqrt(n.dot(n));
        U rgb=colors[k];
        U color=0xff000000u | (channel(rgb,light)<<16) | (channel(rgb>>8,light)<<8) | channel(rgb>>16,light);
        for (int y=y0;y<y1;y++) for (int x=x0;x<x1;x++) {
            double dx=x+.5-a.x,dy=y+.5-a.y;
            double s=(dx*v.y-dy*v.x)/n.z, t=(dy*u.x-dx*u.y)/n.z;
            if (s<0 || t<0 || s+t>1) continue;
            int i=y*w+x;
            double z=a.z+s*u.z+t*v.z;
            if (z>depth[i]) {depth[i]=float(z);rgba[i]=color;ids[i]=k+1;}
        }
    }
}
