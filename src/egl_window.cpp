// The distro VTK 9.1 uses a GLX-enabled GLEW. EGL provides GL entry points,
// but has no X display. Only use this initialization for the EGL pbuffer.
#include <vtk_glew.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkSmartPointer.h>
#include <stdexcept>

namespace ve {
namespace {
class EglWindow final : public vtkGenericOpenGLRenderWindow {
public:
    static EglWindow* New() { return new EglWindow; }
    void OpenGLInitContext() override {
        if (!Initialized) {
            const GLenum result = glewInit();
            if ((result != GLEW_OK && result != GLEW_ERROR_NO_GLX_DISPLAY) || !GLEW_VERSION_3_2)
                throw std::runtime_error("EGL context requires OpenGL 3.2 or newer");
            Initialized = true;
            GlewInitValid = true;
            ContextCreationTime.Modified();
        }
        vtkGenericOpenGLRenderWindow::OpenGLInitContext();
    }
};
} // namespace
vtkSmartPointer<vtkGenericOpenGLRenderWindow> makeEglWindow() {
    return vtkSmartPointer<EglWindow>::New();
}
} // namespace ve
