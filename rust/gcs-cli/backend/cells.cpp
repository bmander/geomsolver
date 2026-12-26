// A solid's interior points, membership, tolerances and volume.
#include "occt.hpp"
#include "probe.hpp"
#include <cstdio>
#include <cstdlib>
#include <BRepBndLib.hxx>
#include <gp_Lin.hxx>
#include <Precision.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <array>
#include <OSD_Parallel.hxx>
#include <limits>
#include <cmath>
#include <vector>
#include <sstream>

extern "C" {

// Interior points of a cell with their true distance to its boundary, best
// first. The classifier's tolerance test only looks along its ray, so it is not
// a distance; the extrema solver against the shell is. Candidates are stepped in
// from the cell's faces, then taken halfway along rays between its faces, then
// from a bounded grid over the box, classified at a small tolerance, and the
// distance is measured for at most `measure` spread candidates. No centroid: integrating a spline cell for it cost seconds, and the
// cell's volume is measured once already where the partition is listed. Each
// output row is x, y, z, distance.
// The candidates are taken one after another (each classifier and ray intersector a cell builds costs
// more than the few candidates it takes), the distances measured on every core.
static int cell_samples(const TopoDS_Shape& shape,double* output,int capacity,int measure) {
    if (shape.IsNull() || shape.ShapeType() != TopAbs_SOLID)
        throw std::runtime_error("solid samples need one solid");
    Bnd_Box box;
    BRepBndLib::Add(shape,box,false);
    double x0,y0,z0,x1,y1,z1;
    box.Get(x0,y0,z0,x1,y1,z1);
    const auto started = std::chrono::steady_clock::now();
    const auto since = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count(); };
    std::string trail;
    // What the cell is asked with: a classifier, and rays against its shell.
    struct Probe {
        BRepClass3d_SolidClassifier classify;
        IntCurvesFace_ShapeIntersector rays;
        explicit Probe(const TopoDS_Shape& solid): classify(solid) { rays.Load(solid,Precision::Confusion()); }
    };
    const double diagonal = std::hypot(std::hypot(x1-x0,y1-y0),z1-z0);
    // Whether a point is inside the cell: by the parity of rays from it in fixed directions, each read
    // only where every crossing is a clean one (through a face's interior, not tangent, not at the
    // point itself), three that agree deciding; a point they do not decide, the kernel's classifier's
    // (50-70 ms a point on a cell of spline faces, where a ray is a millisecond or two).
    // `SOLVENT_CELL_CLASSIFIER=kernel`: the kernel's always; `=check`: both, a disagreement refused.
    static const char* which = std::getenv("SOLVENT_CELL_CLASSIFIER");
    const bool kernel_only = which && std::string(which) == "kernel",checking = which && std::string(which) == "check";
    static const gp_Dir directions[6] = {gp_Dir(0.2672612,0.5345225,0.8017837),gp_Dir(-0.7071068,0.4082483,0.5773503),
        gp_Dir(0.3015113,-0.9045340,0.3015113),gp_Dir(0.8164966,0.4082483,-0.4082483),gp_Dir(-0.4364358,-0.2182179,-0.8728716),
        gp_Dir(0.5698029,-0.3798686,-0.7287361)};
    int by_rays = 0,by_kernel = 0;
    const auto kernel = [&](Probe& probe,const gp_Pnt& p) {
        ++by_kernel;
        probe.classify.Perform(p,Precision::Confusion());
        return probe.classify.State() == TopAbs_IN;
    };
    const auto parity = [&](Probe& probe,const gp_Pnt& p) -> int {
        int votes[2] = {0,0},read = 0;
        for (const gp_Dir& d: directions) {
            probe.rays.Perform(gp_Lin(p,d),0.,Precision::Infinite());
            if (!probe.rays.IsDone()) continue;
            bool clean = true;
            for (int k=1;k<=probe.rays.NbPnt() && clean;++k)
                clean = probe.rays.State(k) == TopAbs_IN && probe.rays.Transition(k) != IntCurveSurface_Tangent
                    && probe.rays.WParameter(k) > diagonal*1e-7;
            if (!clean) continue;
            ++votes[probe.rays.NbPnt() & 1];
            if (++read == 3) break;
        }
        return read == 3 && (votes[0] == 3 || votes[1] == 3) ? votes[1] == 3 : -1;
    };
    const auto inside_of = [&](Probe& probe,const gp_Pnt& p) {
        if (kernel_only) return kernel(probe,p);
        const int rays = parity(probe,p);
        if (checking) {
            const bool k = kernel(probe,p);
            if (rays >= 0 && (rays == 1) != k) throw std::runtime_error("a cell's rays and the kernel's classifier disagree at a point");
            return k;
        }
        if (rays >= 0) { ++by_rays; return rays == 1; }
        return kernel(probe,p);
    };
    std::vector<gp_Pnt> inside;
    // A face's point at (u, v) and its outward unit normal there; false where the surface is
    // singular.
    const auto outward = [](const TopoDS_Face& face,const BRepAdaptor_Surface& surface,double u,double v,
        gp_Pnt& p,gp_Vec& n) {
        gp_Vec du,dv;
        surface.D1(u,v,p,du,dv);
        n = du.Crossed(dv);
        if (n.Magnitude() <= 1e-12) return false;
        n.Normalize();
        if (face.Orientation() == TopAbs_REVERSED) n.Reverse();
        return true;
    };
    // Where a ray from a point of `face` along its inward normal next meets the shell, if it
    // does: the points before it are inside the cell by geometry alone. The face it starts
    // on is met again within its own tolerance, which a split leaves at tens of nanometres.
    const auto exit = [&](Probe& probe,const gp_Pnt& p,const gp_Vec& inward,const TopoDS_Face& face) {
        double first = Precision::Infinite();
        const double own = 10.*BRep_Tool::Tolerance(face);
        probe.rays.Perform(gp_Lin(p,gp_Dir(inward)),diagonal*1e-7,Precision::Infinite());
        if (probe.rays.IsDone()) for (int k=1;k<=probe.rays.NbPnt();++k) {
            const double w = probe.rays.WParameter(k);
            if (w <= own && probe.rays.Face(k).IsSame(face)) continue;
            first = std::min(first,w);
        }
        return first;
    };
    std::vector<TopoDS_Face> faces;
    for (TopExp_Explorer it(shape,TopAbs_FACE); it.More(); it.Next()) faces.push_back(TopoDS::Face(it.Current()));
    const int count = static_cast<int>(faces.size());
    // A little inward from points of each face, along its inward normal: nearly always
    // inside, where a thin cell leaves most of a grid over its box outside and each miss
    // costs a classification (32 ms each on a tooth space's spline faces). The step is a
    // fraction of the box, then a finer one. The classifier decides each candidate, and the
    // ray along the normal must not have left the cell before it: on a sliver the
    // classifier has put one point inside two cells of one partition.
    // A cell that rules out this many candidates in a row is a sliver the step does not fit: the rays
    // between its faces below find its inside at once, where each more candidate costs a ray.
    const int sliver = 10;
    const double steps[2] = {diagonal*0.02,diagonal*0.005};
    const std::pair<double,double> fractions[5] = {{0.5,0.5},{0.25,0.25},{0.75,0.75},{0.25,0.75},{0.75,0.25}};
    // one classifier and one ray intersector for the cell, which taking the candidates in turn needs
    Probe probe(shape);
    const auto consider = [&](const gp_Pnt& p) {
        if (static_cast<int>(inside.size()) >= measure) return;
        if (inside_of(probe,p)) inside.push_back(p);
    };
    const auto from_faces = [&](const double step) {
        int missed = 0;
        for (int f=0;f<count && static_cast<int>(inside.size()) < measure && missed < sliver;++f) {
            const TopoDS_Face& face = faces[static_cast<size_t>(f)];
            double u0,u1,v0,v1;
            BRepTools::UVBounds(face,u0,u1,v0,v1);
            BRepAdaptor_Surface surface(face);
            for (const auto& [fu,fv]: fractions) {
                if (missed >= sliver) break;
                gp_Pnt p; gp_Vec n;
                if (!outward(face,surface,u0+(u1-u0)*fu,v0+(v1-v0)*fv,p,n)) continue;
                // The ray first: on a sliver it rules out most candidates for less than
                // a classification each.
                if (static_cast<int>(inside.size()) >= measure) continue;
                if (exit(probe,p,n.Reversed(),face) <= step) { ++missed; continue; }
                const size_t before = inside.size();
                consider(p.Translated(n.Multiplied(-step)));
                missed = inside.size() > before ? 0 : missed+1;
            }
        }
    };
    for (const double step: steps) from_faces(step);
    trail += "faces "+std::to_string(inside.size())+" at "+std::to_string(since());
    // Distance to the boundary against the whole shell at once: the extrema
    // solver culls faces by bounding box, where a face-by-face loop does not. Each on its own core.
    TopoDS_Shape boundary;
    for (TopExp_Explorer it(shape,TopAbs_SHELL); it.More(); it.Next()) { boundary = it.Current(); break; }
    if (boundary.IsNull()) throw std::runtime_error("cell has no shell");
    std::vector<std::pair<double,gp_Pnt>> measured;
    const auto measure_all = [&] {
        std::vector<double> d(inside.size(),std::nan(""));
        OSD_Parallel::For(0,static_cast<int>(inside.size()),[&](int i) {
            BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(inside[static_cast<size_t>(i)]).Vertex(),boundary);
            if (distance.IsDone() && distance.NbSolution() >= 1) d[static_cast<size_t>(i)] = distance.Value();
        });
        for (size_t i=0;i<inside.size();++i) if (!std::isnan(d[i])) measured.emplace_back(d[i],inside[i]);
        inside.clear();
    };
    // A sliver long against its thickness (a chamfer's wedge along a tooth) leaves most
    // candidates above outside, or on its boundary, and nearly all of a grid over its box:
    // from points inside each face's trimmed domain, the middle of the ray along the inward
    // normal to where it next meets the shell. The caller probes only a sample more than
    // 0.2 µm from the boundary (`classify`), and wants `capacity` of them; the grid stays
    // the last resort, since each of its misses costs a classification.
    const auto clear = [&] { return static_cast<int>(std::count_if(measured.begin(),measured.end(),
        [](const auto& m) { return m.first > 2e-4; })); };
    measure_all();
    trail += ", measured "+std::to_string(measured.size())+" clear "+std::to_string(clear())+" at "+std::to_string(since());
    if (clear() < capacity) {
        for (int f=0;f<count && static_cast<int>(inside.size()) < measure;++f) {
            const TopoDS_Face& face = faces[static_cast<size_t>(f)];
            double u0,u1,v0,v1;
            BRepTools::UVBounds(face,u0,u1,v0,v1);
            BRepAdaptor_Surface surface(face);
            BRepTopAdaptor_FClass2d domain(face,Precision::PConfusion());
            for (int i=0;i<5 && static_cast<int>(inside.size()) < measure;++i) for (int j=0;j<5;++j) {
                const double u = u0+(u1-u0)*(i+0.5)/5, v = v0+(v1-v0)*(j+0.5)/5;
                if (domain.Perform(gp_Pnt2d(u,v)) != TopAbs_IN) continue;
                gp_Pnt p; gp_Vec n;
                if (!outward(face,surface,u,v,p,n)) continue;
                const double first = exit(probe,p,n.Reversed(),face);
                if (first >= Precision::Infinite()) continue;
                inside.push_back(p.Translated(n.Multiplied(-0.5*first)));
                if (static_cast<int>(inside.size()) >= measure) break;
            }
        }
        measure_all();
        trail += ", rays: clear "+std::to_string(clear())+" at "+std::to_string(since());
    }
    // A coarse grid visited in a spread order, so early candidates are far apart.
    const int n = 5;
    if (clear() < capacity) {
        for (int pass=0;pass<2 && clear() < capacity;++pass) {
            for (int i=0;i<n;++i) for (int j=0;j<n;++j) for (int k=0;k<n;++k) {
                if (((i+j+k)&1) != pass) continue;
                if (static_cast<int>(inside.size()) >= measure) break;
                const gp_Pnt g(x0+(x1-x0)*(i+0.5)/n,y0+(y1-y0)*(j+0.5)/n,z0+(z1-z0)*(k+0.5)/n);
                if (inside_of(probe,g)) inside.push_back(g);
            }
            measure_all();
        }
    }
    trail += ", end clear "+std::to_string(clear())+" at "+std::to_string(since());
    trail += "; "+std::to_string(by_rays)+" points classified by rays, "+std::to_string(by_kernel)+" by the kernel";
    if (std::getenv("SOLVENT_CELL_DEBUG")) fprintf(stderr,"cell samples: %s\n",trail.c_str());
    if (measured.empty()) return 0;
    std::sort(measured.begin(),measured.end(),[](const auto& a,const auto& b) { return a.first > b.first; });
    int written = 0;
    for (const auto& [d,p]: measured) {
        if (written >= capacity) break;
        output[4*written] = p.X(); output[4*written+1] = p.Y(); output[4*written+2] = p.Z(); output[4*written+3] = d;
        ++written;
    }

    return written;
}
// `cell_samples` of several cells, each on its own core: `output` holds `capacity` rows of four a
// cell, `written` how many of them each cell filled.
int solvent_cad_solids_samples(Cad* cad,const int* ids,int count,double* output,int capacity,int measure,int* written) noexcept {
    SOLVENT_PROBE("solvent_cad_solids_samples");
    return guarded(cad,[&] {
        if (!ids || !output || !written || count < 0 || capacity < 1 || measure < 1)
            throw std::runtime_error("solid samples need buffers and positive counts");
        std::vector<TopoDS_Shape> cells;
        for (int i=0;i<count;++i) cells.push_back(cad->at(ids[i]));
        std::vector<std::string> failed(static_cast<size_t>(count));
        OSD_Parallel::For(0,count,[&](int i) {
            try { written[i] = cell_samples(cells[static_cast<size_t>(i)],output+4*capacity*i,capacity,measure); }
            catch (const Standard_Failure& e) { failed[static_cast<size_t>(i)] = e.GetMessageString(); }
            catch (const std::exception& e) { failed[static_cast<size_t>(i)] = e.what(); }
            catch (...) { failed[static_cast<size_t>(i)] = "unknown native CAD exception"; }
        });
        for (const auto& message: failed) if (!message.empty()) throw std::runtime_error(message);
        return count;
    });
}

// Classify many points against one solid: 0 outside, 1 inside, 2 within
// tolerance of the boundary. One classifier serves the whole batch, since its
// construction dominates a single query on spline-bounded solids.
int solvent_cad_solid_contains(Cad* cad,int id,const double* points,int count,double tolerance,
    int* output) noexcept {
    SOLVENT_PROBE("solvent_cad_solid_contains");
    return guarded(cad,[&] {
        if (!points || !output || count < 1 || !std::isfinite(tolerance) || tolerance <= 0)
            throw std::runtime_error("solid classification needs points, an output buffer and positive tolerance");
        BRepClass3d_SolidClassifier classify(cad->at(id));
        for (int i=0;i<count;++i) {
            const double* p = points+3*i;
            classify.Perform(gp_Pnt(p[0],p[1],p[2]),tolerance);
            switch (classify.State()) {
            case TopAbs_OUT: output[i] = 0; break;
            case TopAbs_IN: output[i] = 1; break;
            case TopAbs_ON: output[i] = 2; break;
            default: throw std::runtime_error("solid classification is unresolved");
            }
        }
        return 0;
    });
}

// Largest vertex, edge and face tolerance the kernel carries on the shape: the
// geometric slack its topology claims, which any accuracy statement must include.
int solvent_cad_tolerance(Cad* cad,int id,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_tolerance");
    return guarded(cad,[&] {
        if (!output) throw std::runtime_error("tolerance needs an output buffer");
        const auto& shape = cad->at(id);
        output[0] = BRep_Tool::MaxTolerance(shape,TopAbs_VERTEX);
        output[1] = BRep_Tool::MaxTolerance(shape,TopAbs_EDGE);
        output[2] = BRep_Tool::MaxTolerance(shape,TopAbs_FACE);
        return 0;
    });
}

int solvent_cad_volume(Cad* cad,int id,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_volume");
    return guarded(cad,[&] {
        if (!output) throw std::runtime_error("volume needs an output buffer");
        output[0] = cad->volume_of(id);
        return 0;
    });
}

// The volume as `BRepGProp::VolumeProperties` gives it, what a program that opens the file calls:
// with no tolerance (`eps` 0) a fixed rule over each face's region as its curves in the face's
// parameters bound it, else its adaptive rule to `eps`. A curve run off its sheet leads either
// astray where `volume`'s does not go.
int solvent_cad_plain_volume(Cad* cad,int id,double eps,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_plain_volume");
    return guarded(cad,[&] {
        if (!output) throw std::runtime_error("volume needs an output buffer");
        GProp_GProps props;
        if (eps > 0) BRepGProp::VolumeProperties(cad->at(id),props,eps); else BRepGProp::VolumeProperties(cad->at(id),props);
        output[0] = props.Mass();
        return 0;
    });
}

// How far the volume moves with the point its faces' fluxes are taken about, over the six a shape's
// size from its own along the axes: nought for faces that close, and where their curves in the
// faces' parameters leave gaps at the corners, how little the figure says.
int solvent_cad_volume_spread(Cad* cad,int id,double* output) noexcept {
    SOLVENT_PROBE("solvent_cad_volume_spread");
    return guarded(cad,[&] {
        if (!output) throw std::runtime_error("volume needs an output buffer");
        const TopoDS_Shape& shape = cad->at(id);
        gp_XYZ sum(0,0,0);
        std::vector<gp_XYZ> points;
        for (TopExp_Explorer it(shape,TopAbs_VERTEX); it.More(); it.Next()) points.push_back(BRep_Tool::Pnt(TopoDS::Vertex(it.Current())).XYZ());
        for (const gp_XYZ& p : points) sum += p;
        if (!points.empty()) sum /= static_cast<double>(points.size());
        double size = 0.;
        for (const gp_XYZ& p : points) size = std::max(size,(p-sum).Modulus());
        std::vector<TopoDS_Face> faces;
        for (TopExp_Explorer it(shape,TopAbs_FACE); it.More(); it.Next()) faces.push_back(TopoDS::Face(it.Current()));
        const double whole = cad->volume_of(id);
        output[0] = 0.;
        for (int k=0;k<6;++k) {
            gp_XYZ p = sum;
            p.SetCoord(k/2+1,p.Coord(k/2+1)+(k%2 ? -size : size));
            output[0] = std::max(output[0],std::abs(flux(faces,gp_Pnt(p))-whole));
        }
        return 0;
    });
}
}
