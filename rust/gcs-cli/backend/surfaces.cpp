// Surface fitting through a grid, and bounded face queries.
#include "occt.hpp"
#include "probe.hpp"
#include <BRepAdaptor_Surface.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRep_Tool.hxx>
#include <BRepTools.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt2d.hxx>
#include <cmath>

static void surface_sample(const TopoDS_Face& face,const gp_Pnt2d& uv,bool oriented,double* output) {
    TopLoc_Location location;
    auto surface = BRep_Tool::Surface(face,location);
    if (surface.IsNull()) throw std::runtime_error("face has no surface");
    gp_Pnt p;
    gp_Vec du,dv;
    surface->D1(uv.X(),uv.Y(),p,du,dv);
    p.Transform(location.Transformation());
    du.Transform(location.Transformation()); dv.Transform(location.Transformation());
    gp_Vec n = du.Crossed(dv);
    if (n.SquareMagnitude() <= 0) throw std::runtime_error("singular face query");
    n.Normalize();
    if (oriented) {
        if (face.Orientation() == TopAbs_REVERSED) n.Reverse();
        else if (face.Orientation() != TopAbs_FORWARD)
            throw std::runtime_error("face has no boundary orientation");
    }
    for (int k=1;k<=3;++k) {
        output[k-1] = p.Coord(k); output[k+2] = n.Coord(k);
        if (!std::isfinite(output[k-1]) || !std::isfinite(output[k+2]))
            throw std::runtime_error("nonfinite face query");
    }
}

static int membership(const TopoDS_Face& face,const gp_Pnt2d& uv,double tolerance) {
    BRepClass_FaceClassifier classify(face,uv,tolerance);
    switch (classify.State()) {
    case TopAbs_OUT: return 0;
    case TopAbs_IN: return 1;
    case TopAbs_ON: return 2;
    default: throw std::runtime_error("native face classification is unresolved");
    }
}

extern "C" {
// Query the bounded native face, including trim membership and orientation.
// Coordinates span this face's UV box, not its supporting surface's domain.
// Holes/outside regions return 0 and leave output untouched.
// Returns 1 inside or 2 on a trim, with position and oriented unit normal.
int solvent_cad_face_point(Cad* cad,int id,double u,double v,double tolerance,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_face_point");
    return guarded(cad,[&] {
        if (!output || !std::isfinite(tolerance) || tolerance <= 0)
            throw std::runtime_error("face query needs an output buffer and positive tolerance");
        if (!std::isfinite(u) || !std::isfinite(v) || u < 0 || u > 1 || v < 0 || v > 1)
            throw std::runtime_error("face query parameters must lie in [0,1]");
        const auto face = TopoDS::Face(cad->at(id));
        double a,b,c,d;
        BRepTools::UVBounds(face,a,b,c,d);
        for (double x: {a,b,c,d}) if (!std::isfinite(x) || Precision::IsInfinite(x))
            throw std::runtime_error("face query needs finite trim bounds");
        if (a >= b || c >= d) throw std::runtime_error("degenerate face bounds");
        const gp_Pnt2d uv(a+(b-a)*u,c+(d-c)*v);
        const int state = membership(face,uv,tolerance);
        if (state) surface_sample(face,uv,true,output);
        return state;
    });
}

// Count first with faces=null/capacity=0, then retrieve session-owned handles.
int solvent_cad_faces(Cad* cad,int source,int* output,int capacity) noexcept {
    SOLVENT_PROBE("solvent_cad_faces");
    return guarded(cad,[&] {
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(cad->at(source),TopAbs_FACE,faces);
        const int count = faces.Extent();
        if (!output && capacity == 0) return count;
        if (!output || capacity < count) throw std::runtime_error("face buffer is too small");
        for (int i=1;i<=count;++i) output[i-1] = cad->put(faces(i));
        return count;
    });
}
// The kind of a face's supporting surface: GeomAbs_SurfaceType's order (0 plane, 1 cylinder,
// 2 cone, 3 sphere, 4 torus, 5 Bezier, 6 B-spline, 7 revolution, 8 extrusion, 9 offset, 10 other).
int solvent_cad_face_kind(Cad* cad,int id) noexcept {
    SOLVENT_PROBE("solvent_cad_face_kind");
    return guarded(cad,[&] {
        const auto face = TopoDS::Face(cad->at(id));
        return static_cast<int>(BRepAdaptor_Surface(face,false).GetType());
    });
}
// A face's supporting surface on an even nu x nv grid over its UV box, row-major with u the
// first: six doubles a point, position and oriented unit normal. No trim test, so it reads a
// fitted sheet's whole chart quickly.
int solvent_cad_surface_grid(Cad* cad,int id,int nu,int nv,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_surface_grid");
    return guarded(cad,[&] {
        if (!output || nu < 2 || nv < 2) throw std::runtime_error("surface grid needs an output buffer and two points a side");
        const auto face = TopoDS::Face(cad->at(id));
        double a,b,c,d;
        BRepTools::UVBounds(face,a,b,c,d);
        for (double x: {a,b,c,d}) if (!std::isfinite(x) || Precision::IsInfinite(x))
            throw std::runtime_error("surface grid needs finite face bounds");
        for (int i=0;i<nu;++i) for (int j=0;j<nv;++j)
            surface_sample(face,gp_Pnt2d(a+(b-a)*i/(nu-1),c+(d-c)*j/(nv-1)),true,output+6*(i*nv+j));
        return 0;
    });
}
// The same grid's positions alone, three doubles a point: a sphere's pole or a cone's apex, where
// there is no normal, has one still.
int solvent_cad_surface_points(Cad* cad,int id,int nu,int nv,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_surface_points");
    return guarded(cad,[&] {
        if (!output || nu < 2 || nv < 2) throw std::runtime_error("surface points need an output buffer and two points a side");
        const auto face = TopoDS::Face(cad->at(id));
        double a,b,c,d;
        BRepTools::UVBounds(face,a,b,c,d);
        TopLoc_Location location;
        auto surface = BRep_Tool::Surface(face,location);
        if (surface.IsNull()) throw std::runtime_error("face has no surface");
        for (int i=0;i<nu;++i) for (int j=0;j<nv;++j) {
            const gp_Pnt p = surface->Value(a+(b-a)*i/(nu-1),c+(d-c)*j/(nv-1)).Transformed(location.Transformation());
            for (int k=1;k<=3;++k) {
                double& x = output[3*(i*nv+j)+k-1] = p.Coord(k);
                if (!std::isfinite(x)) throw std::runtime_error("nonfinite face query");
            }
        }
        return 0;
    });
}
}
