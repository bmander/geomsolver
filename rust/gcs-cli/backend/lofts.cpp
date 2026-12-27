// The test-only oracles of a loft and of a sweep along a path (#243): the sections, rails and
// spines a test states, laid through by the kernel's own sweeping tools (`tests/loft_oracle.rs`).
#include "occt.hpp"
#include "probe.hpp"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomFill.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Surface.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <algorithm>
#include <cmath>

static gp_Pnt at(const double* p) { return gp_Pnt(p[0],p[1],p[2]); }
static TopoDS_Wire wire(Cad* cad,const int* edges,int count) {
    BRepBuilderAPI_MakeWire made;
    for (int k = 0; k < count; ++k) {
        made.Add(TopoDS::Edge(cad->at(edges[k])));
        if (!made.IsDone()) throw std::runtime_error("edges make no wire");
    }
    return made.Wire();
}

extern "C" {
// A solid through `sections` closed wires of `per` edges each, edge `k` of one laid to edge `k` of
// the next (`BRepOffsetAPI_ThruSections`): ruled between each two, or one smooth sheet an edge.
int solvent_cad_through(Cad* cad,const int* edges,int sections,int per,int ruled) noexcept {
    SOLVENT_PROBE("solvent_cad_through");
    return guarded(cad,[&] {
        if (sections < 2 || per < 1) throw std::runtime_error("a loft needs two sections of edges");
        BRepOffsetAPI_ThruSections loft(Standard_True,ruled ? Standard_True : Standard_False,1e-9);
        loft.CheckCompatibility(Standard_False);
        // (the last the first's own edges: the one wire twice, which closes the loft on itself)
        const TopoDS_Wire first = wire(cad,edges,per);
        for (int s = 0; s < sections; ++s) {
            const int* own = edges+s*per;
            loft.AddWire(std::equal(own,own+per,edges) ? first : wire(cad,own,per));
        }
        loft.Build();
        if (!loft.IsDone()) throw std::runtime_error("loft failed");
        return cad->put(loft.Shape());
    });
}
// The C2 cubic through `count` points, point `k` at the parameter `k`, leaving the first and
// reaching the last at the rates `ends` gives (xyz each): an edge.
int solvent_cad_rail(Cad* cad,int count,const double* points,const double* ends) noexcept {
    SOLVENT_PROBE("solvent_cad_rail");
    return guarded(cad,[&] {
        Handle(TColgp_HArray1OfPnt) through = new TColgp_HArray1OfPnt(1,count);
        Handle(TColStd_HArray1OfReal) when = new TColStd_HArray1OfReal(1,count);
        for (int k = 0; k < count; ++k) { through->SetValue(k+1,at(points+3*k)); when->SetValue(k+1,k); }
        GeomAPI_Interpolate fit(through,when,Standard_False,1e-12);
        fit.Load(gp_Vec(ends[0],ends[1],ends[2]),gp_Vec(ends[3],ends[4],ends[5]),Standard_False);
        fit.Perform();
        if (!fit.IsDone()) throw std::runtime_error("a rail does not interpolate");
        return cad->put(BRepBuilderAPI_MakeEdge(fit.Curve()).Edge());
    });
}
// A helix of `turns` turns about the axis through `origin`, `r` out along `x` at its start: the
// straight line on its cylinder.
int solvent_cad_helix(Cad* cad,const double* origin,const double* axis,const double* x,double r,double pitch,double turns) noexcept {
    SOLVENT_PROBE("solvent_cad_helix");
    return guarded(cad,[&] {
        const Handle(Geom_CylindricalSurface) on = new Geom_CylindricalSurface(
            gp_Ax3(at(origin),gp_Dir(axis[0],axis[1],axis[2]),gp_Dir(x[0],x[1],x[2])),r);
        const double turn = 2*M_PI,length = turns*std::hypot(turn,pitch);
        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(new Geom2d_Line(gp_Pnt2d(0,0),gp_Dir2d(turn,pitch)),on,0,length).Edge();
        if (!BRepLib::BuildCurves3d(edge,1e-9)) throw std::runtime_error("no helix");
        return cad->put(edge);
    });
}
// The solid between `count` rails in order, the last beside the first: a ruled sheet between each
// two (`GeomFill::Surface`) and the planes their ends lie in, sewn.
int solvent_cad_railed(Cad* cad,const int* rails,int count) noexcept {
    SOLVENT_PROBE("solvent_cad_railed");
    return guarded(cad,[&] {
        BRepBuilderAPI_Sewing sewn(1e-7);
        BRepBuilderAPI_MakePolygon ends[2];
        std::vector<Handle(Geom_Curve)> curves;
        for (int k = 0; k < count; ++k) {
            double from,to;
            curves.push_back(BRep_Tool::Curve(TopoDS::Edge(cad->at(rails[k])),from,to));
            ends[0].Add(curves.back()->Value(from));
            ends[1].Add(curves.back()->Value(to));
        }
        for (int k = 0; k < count; ++k)
            sewn.Add(BRepBuilderAPI_MakeFace(GeomFill::Surface(curves[k],curves[(k+1)%count]),1e-9).Face());
        for (auto& end : ends) {
            end.Close();
            BRepBuilderAPI_MakeFace cap(end.Wire(),true);
            if (!cap.IsDone()) throw std::runtime_error("the rails end in no plane");
            sewn.Add(cap.Face());
        }
        sewn.Perform();
        if (sewn.SewedShape().ShapeType() != TopAbs_SHELL) throw std::runtime_error("the walls sew into no one shell");
        TopoDS_Solid solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(sewn.SewedShape())).Solid();
        if (!BRepLib::OrientClosedSolid(solid)) throw std::runtime_error("the walls close nothing");
        return cad->put(solid);
    });
}
// A closed wire swept along a spine (`BRepOffsetAPI_MakePipeShell`), its trihedron the corrected
// Frenet one (`about` null), Frenet's (`about` all nought), or one keeping the direction `about`;
// or turned to face another wire, `beside`, met at each place's own plane. To `tolerance`.
int solvent_cad_pipe(Cad* cad,const int* spine,int links,const int* section,int count,const double* about,
    const int* beside,int followed,double tolerance) noexcept {
    SOLVENT_PROBE("solvent_cad_pipe");
    return guarded(cad,[&] {
        BRepOffsetAPI_MakePipeShell pipe(wire(cad,spine,links));
        if (followed > 0) pipe.SetMode(wire(cad,beside,followed),Standard_False);
        else if (!about) pipe.SetMode(Standard_False);
        else if (about[0] == 0 && about[1] == 0 && about[2] == 0) pipe.SetMode(Standard_True);
        else pipe.SetMode(gp_Dir(about[0],about[1],about[2]));
        pipe.SetTolerance(tolerance,tolerance,1e-4);
        pipe.SetMaxSegments(1000);
        pipe.Add(wire(cad,section,count));
        pipe.Build();
        if (!pipe.IsDone()) throw std::runtime_error("pipe failed, status "+std::to_string((int)pipe.GetStatus()));
        if (!pipe.MakeSolid()) throw std::runtime_error("pipe makes no solid");
        TopoDS_Solid solid = TopoDS::Solid(pipe.Shape());
        BRepLib::OrientClosedSolid(solid);
        return cad->put(solid);
    });
}
// A shape's area, by the kernel's adaptive rule to 1e-10 of it a face.
int solvent_cad_area(Cad* cad,int id,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_area");
    return guarded(cad,[&] {
        GProp_GProps props;
        BRepGProp::SurfaceProperties(cad->at(id),props,1e-10);
        output[0] = props.Mass();
        return 0;
    });
}
}
