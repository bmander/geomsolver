#pragma once
#include <TopoDS_Shape.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>
#include <gp_Ax1.hxx>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_DataMapOfShapeReal.hxx>
#include <Standard_Failure.hxx>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

// One host session owns every shape. Native operations expose integer handles,
// and no exception may cross the C ABI into Rust.
// A stored shape never changes, so what is learned of it is kept beside it: that it passed
// `validate` (which may reorient it in place, once) and its volume, NaN until measured. A
// member's solid is validated and measured once, not again by each output written from it.
// A session may be called from several threads at once (a body's sweeps are built side by side):
// its tables are guarded, a handle indexes a deque (whose elements stay where they are as it
// grows), and each thread keeps its own last error. Threads share a shape only to read it: an
// operation that would change its input (a Boolean's tolerances) is run non-destructively.
struct Cad {
    int put(const TopoDS_Shape& shape,bool checked = false,double volume = std::numeric_limits<double>::quiet_NaN()) {
        const std::lock_guard<std::mutex> hold(lock);
        shapes.push_back(shape);
        valid.push_back(checked);
        volumes.push_back(volume);
        return static_cast<int>(shapes.size()-1);
    }
    TopoDS_Shape& at(int id) {
        const std::lock_guard<std::mutex> hold(lock);
        return shapes.at(static_cast<size_t>(id));
    }
    // Validate a stored shape unless it already has been.
    void validated(int id);
    // The stored shape's volume, measured once.
    double volume_of(int id);
private:
    std::mutex lock;
    std::deque<TopoDS_Shape> shapes;
    std::deque<char> valid;
    std::deque<double> volumes;
};

// The calling thread's last native error, which `guarded` sets.
std::string& last_error();

template<class F> int guarded(Cad* cad,F fn) noexcept {
    try { return fn(); }
    catch (const Standard_Failure& e) { last_error() = e.GetMessageString(); }
    catch (const std::exception& e) { last_error() = e.what(); }
    catch (...) { last_error() = "unknown native CAD exception"; }
    return -1;
}

// Throws unless the shape is a valid closed solid of positive volume; returns that volume.
// `checked`: the caller has just run the kernel's checker over this very shape, and it passed.
double validate(TopoDS_Shape& shape,bool checked = false);

// A solid's volume, adaptive to 1e-9 relative on each face, its faces integrated on every core.
double volume(const TopoDS_Shape& shape);
// The faces' flux about `origin`: the volume they bound when they close (occt.cpp).
double flux(const std::vector<TopoDS_Face>& faces,const gp_Pnt& origin);
// A shape's area, its faces measured on every core (occt.cpp).
double area(const TopoDS_Shape& shape);
// The kernel's checker.
bool valid(const TopoDS_Shape& shape);
// Whether Booleans run their intersections on every core (occt.cpp).
bool parallel_booleans();
// The same over one closed solid, its faces on every core (occt.cpp).
bool valid_solid(const TopoDS_Shape& shape);
// Its closure and orientation alone, where its faces were checked already (occt.cpp).
bool closed_and_oriented(const TopoDS_Shape& shape);

// Raise `worst` to the chordal sag a meshed face has, and `at` to where (occt.cpp).
void face_sag(const TopoDS_Face& face,double& worst,gp_Pnt& at);

// What the kernel's checker finds wrong with a shape, for a message.
std::string invalidity(const TopoDS_Shape& shape);
