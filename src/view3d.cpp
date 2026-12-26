#include "gui.hpp"
#include <QMouseEvent>
#include <QImage>
#ifdef VE_EGL
#include <EGL/egl.h>
#include <EGL/eglext.h>
#endif
#include <QVTKInteractor.h>
#include <QVTKOpenGLNativeWidget.h>
#include <vtkActor.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkCubeSource.h>
#include <vtkCylinderSource.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkMatrix4x4.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>
#include <algorithm>

namespace ve {
#ifdef VE_EGL
vtkSmartPointer<vtkGenericOpenGLRenderWindow> makeEglWindow();
#endif
namespace {
class Viewport final : public QVTKOpenGLNativeWidget {
public:
    using QVTKOpenGLNativeWidget::QVTKOpenGLNativeWidget;
    std::function<void(int, int)> click;
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::LeftButton && (e->modifiers() & Qt::ControlModifier)) {
            click(e->x() * devicePixelRatioF(), (height() - e->y() - 1) * devicePixelRatioF());
            e->accept();
        } else
            QVTKOpenGLNativeWidget::mousePressEvent(e);
    }
};
using Actor = vtkSmartPointer<vtkActor>;
using Poly = vtkSmartPointer<vtkPolyData>;
void transform(vtkMatrix4x4* m, const Pose& p) {
    auto r = p.q.toRotationMatrix();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            m->SetElement(i, j, r(i, j));
        m->SetElement(i, 3, p.p[i]);
    }
}
void lines(vtkPolyData* data, const std::vector<Vec>& pts, bool connected) {
    vtkNew<vtkPoints> vertices;
    vtkNew<vtkCellArray> segments;
    for (auto& p : pts) {
        vtkIdType i = vertices->InsertNextPoint(p.data());
        if (i > 0 && (connected || i % 2)) {
            vtkIdType ids[] = {i - 1, i};
            segments->InsertNextCell(2, ids);
        }
    }
    data->SetPoints(vertices);
    data->SetLines(segments);
}
} // namespace
struct View3D::Impl {
    Viewport* screen;
    vtkSmartPointer<vtkGenericOpenGLRenderWindow> window =
        vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
    vtkNew<vtkRenderer> renderer;
    vtkNew<vtkMatrix4x4> base, lidar;
    vtkNew<vtkPolyData> dots, beams, trail, grid;
    Actor dotsActor, raysActor, trailActor, gridActor;
    std::vector<Actor> sceneActors, robot;
    Config cfg;
    Vec center, span;
    Cloud rendered;
    bool reduced = false;
    int mode = -1;
    Actor actor(vtkPolyData* poly, Vec color) {
        vtkNew<vtkPolyDataMapper> mapper;
        mapper->SetInputData(poly);
        mapper->ScalarVisibilityOff();
        auto a = Actor::New();
        a->SetMapper(mapper);
        auto* prop = a->GetProperty();
        prop->SetColor(color.data());
        prop->SetAmbient(.33);
        prop->SetDiffuse(.67);
        renderer->AddActor(a);
        return a;
    }
    Actor overlay(vtkPolyData* poly, Vec color, double width) {
        auto a = actor(poly, color);
        a->GetProperty()->LightingOff();
        a->GetProperty()->SetLineWidth(width);
        return a;
    }
    void piece(Vec p, Vec size, Vec color, bool round = false, bool sensor = false) {
        Actor a;
        if (round) {
            vtkNew<vtkCylinderSource> s;
            s->SetHeight(size.y());
            s->SetRadius(size.x());
            s->SetResolution(32);
            s->Update();
            a = actor(s->GetOutput(), color);
            if (sensor)
                a->RotateX(90);
        } else {
            vtkNew<vtkCubeSource> s;
            s->SetXLength(size.x());
            s->SetYLength(size.y());
            s->SetZLength(size.z());
            s->Update();
            a = actor(s->GetOutput(), color);
        }
        a->SetPosition(p.data());
        a->SetUserMatrix(sensor ? lidar.GetPointer() : base.GetPointer());
        robot.push_back(a);
    }
    Impl(QWidget* parent, const Scene& scene, const Config& c)
        : screen(parent ? new Viewport(parent) : nullptr), cfg(c),
          center((scene.upper() + scene.lower()) * .5), span(scene.upper() - scene.lower()) {
#ifdef VE_EGL
        if (!screen)
            window = makeEglWindow();
#endif
        window->SetMultiSamples(0);
        window->AddRenderer(renderer);
        if (screen) {
            screen->setRenderWindow(window);
            vtkNew<vtkInteractorStyleTrackballCamera> style;
            screen->interactor()->SetInteractorStyle(style);
        }
        renderer->SetBackground(.046, .075, .118);
        renderer->SetBackground2(.15, .21, .29);
        renderer->GradientBackgroundOn();
        for (const auto& obj : scene.surfaces()) {
            vtkNew<vtkPoints> v;
            vtkNew<vtkCellArray> polys;
            for (const auto& p : obj.vertices)
                v->InsertNextPoint(p.data());
            for (auto f : obj.faces) {
                vtkIdType ids[] = {f[0], f[1], f[2]};
                polys->InsertNextCell(3, ids);
            }
            vtkNew<vtkPolyData> data;
            data->SetPoints(v);
            data->SetPolys(polys);
            auto a = actor(data, obj.color);
            if (isWhiteFloor(obj))
                a->GetProperty()->LightingOff();
            // Keep the front of a closed room readable without removing any scan geometry.
            if (obj.name == "south" || obj.name == "west" || obj.name == "ceiling")
                a->GetProperty()->SetOpacity(.13);
            sceneActors.push_back(a);
        }
        std::vector<Vec> lattice;
        auto lo = scene.lower(), hi = scene.upper();
        double unit = std::max(1., std::ceil(span.maxCoeff() / 200.));
        for (double x = std::ceil(lo.x() / unit) * unit; x <= hi.x(); x += unit) {
            lattice.emplace_back(x, lo.y(), .006);
            lattice.emplace_back(x, hi.y(), .006);
        }
        for (double y = std::ceil(lo.y() / unit) * unit; y <= hi.y(); y += unit) {
            lattice.emplace_back(lo.x(), y, .006);
            lattice.emplace_back(hi.x(), y, .006);
        }
        lines(grid, lattice, false);
        gridActor = overlay(grid, {.61, .72, .83}, 1);
        gridActor->GetProperty()->SetOpacity(.38);
        dotsActor = overlay(dots, {.16, 1., .84}, 1);
        dotsActor->GetProperty()->SetPointSize(2.);
        dotsActor->GetProperty()->SetRepresentationToPoints();
        auto* mapper = vtkPolyDataMapper::SafeDownCast(dotsActor->GetMapper());
        mapper->SetResolveCoincidentTopologyToPolygonOffset();
        mapper->SetRelativeCoincidentTopologyPointOffsetParameter(-3);
        raysActor = overlay(beams, {.16, .96, .86}, 1);
        raysActor->GetProperty()->SetOpacity(.52);
        trailActor = overlay(trail, {1., .63, .14}, 3);
        piece({0, 0, 0}, {1.32, .86, .32}, {.08, .37, .91});
        piece({0, 0, .2}, {1.14, .74, .1}, {.4, .71, 1.});
        for (double x : {-.44, .44})
            for (double y : {-.48, .48}) {
                piece({x, y, -.04}, {.24, .18, 0}, {.045, .07, .1}, true);
                piece({x, y * 1.19, -.04}, {.12, .03, 0}, {.46, .54, .66}, true);
            }
        piece({.665, 0, .06}, {.025, .68, .063}, {.98, .96, .62});
        if (cfg.lidar_mount.p.norm() > 1e-6) {
            vtkNew<vtkPolyData> support;
            lines(support, {Vec::Zero(), cfg.lidar_mount.p}, false);
            auto stem = overlay(support, {.2, .25, .3}, 3);
            stem->SetUserMatrix(base);
            robot.push_back(stem);
        }
        piece({0, 0, -.04}, {.18, .17, 0}, {.045, .06, .1}, true, true);
        piece({0, 0, .04}, {.183, .052, 0}, {.1, .95, .86}, true, true);
        piece({0, 0, .09}, {.17, .046, 0}, {.89, .96, 1.}, true, true);
        for (int i = 0; i < 3; ++i) {
            vtkNew<vtkPolyData> axis;
            Vec end = Vec::Unit(i) * 1.12;
            std::vector<Vec> l{Vec::Zero(), end};
            for (double sign : {-1., 1.}) {
                l.push_back(end);
                l.push_back(end * .8 + Vec::Unit((i + 1) % 3) * (.095 * sign));
            }
            lines(axis, l, false);
            auto a = overlay(axis, Vec::Constant(.19) + Vec::Unit(i) * .8, 3);
            a->SetUserMatrix(base);
            robot.push_back(a);
        }
    }
    void updateScan(const Cloud& scan, bool simplify = true) {
        if (!scan || (rendered == scan && reduced == simplify))
            return;
        reduced = simplify;
        rendered = scan;
        vtkNew<vtkPoints> pts;
        vtkNew<vtkCellArray> verts;
        pts->Allocate(scan->points.size());
        std::vector<Vec> samples;
        const auto& elev = cfg.elevation_deg;
        int ring = std::min_element(elev.begin(), elev.end(),
                                    [](double a, double b) { return std::abs(a) < std::abs(b); }) -
                   elev.begin();
        vtkIdType id = 0;
        for (auto& p : scan->points) {
            if (!simplify || (p.column % std::max(1, cfg.columns / 450) == 0 &&
                              p.ring % std::max(1, int(elev.size() / 24)) == 0)) {
                pts->InsertNextPoint(p.world.data());
                verts->InsertNextCell(1, &id);
                ++id;
            }
            if (p.column % std::max(1, cfg.columns / 90) == 0 && p.ring == ring) {
                samples.push_back(scan->columns[p.column].p);
                samples.push_back(p.world.cast<double>());
            }
        }
        dots->SetPoints(pts);
        dots->SetVerts(verts);
        lines(beams, samples, false);
    }
    void camera(const Pose& pose, int newMode, bool reset) {
        auto* cam = renderer->GetActiveCamera();
        if (newMode != mode || reset) {
            cam->ParallelProjectionOff();
            if (newMode == 0) {
                Vec eye = center + Vec(-.39, -1., 1.17) * span.norm();
                cam->SetPosition(eye.data());
                cam->SetFocalPoint(center.data());
                cam->SetViewUp(0, 0, 1);
                const double aspect = double(std::max(1, screen ? screen->width() : 1440)) /
                                      std::max(1, screen ? screen->height() : 960);
                cam->SetViewAngle(std::max(32., 2. * std::atan(.4 / aspect) / deg));
            }
            mode = newMode;
        }
        if (mode == 1 || mode == 2) {
            Vec eye = pose.point(mode == 1 ? Vec(-5, 0, 3.2) : cfg.lidar_mount.p);
            Vec focus = mode == 1 ? pose.point({1.8, 0, .35}) : eye + pose.q * Vec::UnitX();
            Vec up = pose.q * Vec::UnitZ();
            cam->SetPosition(eye.data());
            cam->SetFocalPoint(focus.data());
            cam->SetViewUp(up.data());
            cam->SetViewAngle(mode == 1 ? 59 : 80);
        }
        for (auto& item : robot)
            item->SetVisibility(mode != 2);
        renderer->ResetCameraClippingRange();
        if (mode == 2)
            cam->SetClippingRange(.03, std::max(100., span.norm() * 3));
    }
};
View3D::View3D(QWidget* parent, const Scene& scene, const Config& cfg)
    : d(std::make_unique<Impl>(parent, scene, cfg)) {
    d->screen->click = [this](int x, int y) {
        auto ray = [&](double z) -> Vec {
            auto* r = d->renderer.GetPointer();
            r->SetDisplayPoint(x, y, z);
            r->DisplayToWorld();
            auto* p = r->GetWorldPoint();
            return Vec(p[0], p[1], p[2]) / p[3];
        };
        Vec a = ray(0), v = ray(1) - a;
        if (std::abs(v.z()) < 1e-9)
            return;
        const double t = -a.z() / v.z();
        Vec point = a + t * v;
        if (t >= 0 && point.allFinite() && place)
            place(point.x(), point.y());
    };
}
View3D::~View3D() {
    delete d->screen;
}
QWidget* View3D::widget() {
    return d->screen;
}
void View3D::update(const Frame& f, Layers mask, int camera, bool reset) {
    transform(d->base, f.body);
    transform(d->lidar, f.body * d->cfg.lidar_mount);
    d->updateScan(f.cloud, mask.environment);
    lines(d->trail, f.trail, true);
    for (auto& a : d->sceneActors)
        a->SetVisibility(mask.environment);
    d->dotsActor->SetVisibility(mask.points);
    d->raysActor->SetVisibility(mask.rays);
    d->trailActor->SetVisibility(mask.trail);
    d->gridActor->SetVisibility(mask.grid);
    d->camera(f.body, camera, reset);
    d->window->Render();
}
} // namespace ve

namespace ve {
void View3D::save(const Path& file, const Scene& scene, const Config& cfg, const Frame& frame) {
#ifdef VE_EGL
    if (std::filesystem::exists(file))
        throw std::runtime_error("Output already exists: " + file.string());
    constexpr int width = 1440, height = 960;
    struct Context {
        EGLDisplay d = EGL_NO_DISPLAY;
        EGLSurface s = EGL_NO_SURFACE;
        EGLContext gl = EGL_NO_CONTEXT;
        ~Context() {
            if (d == EGL_NO_DISPLAY)
                return;
            eglMakeCurrent(d, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            if (gl != EGL_NO_CONTEXT)
                eglDestroyContext(d, gl);
            if (s != EGL_NO_SURFACE)
                eglDestroySurface(d, s);
            eglTerminate(d);
        }
    } context;
    auto d = context.d =
        eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
    if (d == EGL_NO_DISPLAY || !eglInitialize(d, nullptr, nullptr) || !eglBindAPI(EGL_OPENGL_API))
        throw std::runtime_error("OpenGL via surfaceless EGL is unavailable. Use --map-png.");
    const EGLint opts[] = {EGL_SURFACE_TYPE,
                           EGL_PBUFFER_BIT,
                           EGL_RENDERABLE_TYPE,
                           EGL_OPENGL_BIT,
                           EGL_RED_SIZE,
                           8,
                           EGL_GREEN_SIZE,
                           8,
                           EGL_BLUE_SIZE,
                           8,
                           EGL_DEPTH_SIZE,
                           24,
                           EGL_NONE};
    EGLConfig conf{};
    EGLint count = 0;
    if (!eglChooseConfig(d, opts, &conf, 1, &count) || !count)
        throw std::runtime_error("No EGL configuration");
    const EGLint size[] = {EGL_WIDTH, width, EGL_HEIGHT, height, EGL_NONE};
    context.s = eglCreatePbufferSurface(d, conf, size);
    context.gl = eglCreateContext(d, conf, EGL_NO_CONTEXT, nullptr);
    if (!context.s || !context.gl || !eglMakeCurrent(d, context.s, context.s, context.gl))
        throw std::runtime_error("EGL context not available");
    Impl v(nullptr, scene, cfg);
    auto* win = v.window.GetPointer();
    win->SetIsCurrent(true);
    win->SetSupportsOpenGL(1);
    win->SetOwnContext(false);
    win->SetSize(width, height);
    win->SetOffScreenRendering(1);
    win->SetSwapBuffers(false);
    win->OpenGLInit();
    transform(v.base, frame.body);
    transform(v.lidar, frame.body * cfg.lidar_mount);
    v.updateScan(frame.cloud);
    lines(v.trail, frame.trail, true);
    v.camera(frame.body, 0, true);
    win->Render();
    std::unique_ptr<unsigned char[]> pixels(win->GetPixelData(0, 0, width - 1, height - 1, 0, 0));
    if (!pixels || !QImage(pixels.get(), width, height, width * 3, QImage::Format_RGB888)
                        .mirrored()
                        .save(QString::fromStdString(file.string()), "PNG"))
        throw std::runtime_error("Unable to render " + file.string());
    win->Finalize();
#else
    (void)file;
    (void)scene;
    (void)cfg;
    (void)frame;
    throw std::runtime_error("Built without EGL. Use --map-png.");
#endif
}
} // namespace ve
