// Simple standalone Metal 3D example: renders a lit, spinning 3D box on macOS.
//
// Build directly with clang++ (no Xcode project or external dependencies needed):
//   clang++ -std=c++17 -fobjc-arc examples/metal_spinning_box.mm \
//     -framework Cocoa -framework Metal -framework MetalKit -framework QuartzCore \
//     -o metal_spinning_box
//
// Run:
//   ./metal_spinning_box

#import <Cocoa/Cocoa.h>
#import <Metal/Metal.h>
#import <MetalKit/MetalKit.h>
#import <QuartzCore/QuartzCore.h>
#include <simd/simd.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace {

struct Vertex {
  simd::float3 position;
  simd::float3 normal;
  simd::float3 color;
};

struct Uniforms {
  simd::float4x4 mvp;
  simd::float4x4 model;
};

// Metal Shading Language (MSL) source compiled at runtime so this example works
// with just macOS Command Line Tools (no offline `xcrun metal` required).
static NSString* const kShaderSource = @R"(
#include <metal_stdlib>
using namespace metal;

struct VertexIn {
  float3 position [[attribute(0)]];
  float3 normal   [[attribute(1)]];
  float3 color    [[attribute(2)]];
};

struct Uniforms {
  float4x4 mvp;
  float4x4 model;
};

struct VertexOut {
  float4 position [[position]];
  float3 worldNormal;
  float3 color;
};

vertex VertexOut vertex_main(VertexIn in [[stage_in]],
                             constant Uniforms& u [[buffer(1)]]) {
  VertexOut out;
  out.position = u.mvp * float4(in.position, 1.0);
  out.worldNormal = normalize((u.model * float4(in.normal, 0.0)).xyz);
  out.color = in.color;
  return out;
}

fragment float4 fragment_main(VertexOut in [[stage_in]]) {
  float3 n = normalize(in.worldNormal);
  float3 lightDir = normalize(float3(0.6, 0.8, 1.0));
  float3 viewDir  = float3(0.0, 0.0, 1.0);

  float ambient = 0.22;
  float diffuse = max(dot(n, lightDir), 0.0);
  float3 halfVec = normalize(lightDir + viewDir);
  float specular = pow(max(dot(n, halfVec), 0.0), 32.0) * 0.25;

  float3 lit = in.color * (ambient + 0.78 * diffuse) + float3(specular);
  return float4(lit, 1.0);
}
)";

// Right-handed perspective projection for Metal NDC z in [0, 1].
simd::float4x4 makePerspective(float fovYRadians, float aspect, float nearZ,
                               float farZ) {
  float ys = 1.0f / std::tan(fovYRadians * 0.5f);
  float xs = ys / aspect;
  float zs = farZ / (nearZ - farZ);
  float tz = (farZ * nearZ) / (nearZ - farZ);
  return simd::float4x4{
      simd::float4{xs, 0.0f, 0.0f, 0.0f},
      simd::float4{0.0f, ys, 0.0f, 0.0f},
      simd::float4{0.0f, 0.0f, zs, -1.0f},
      simd::float4{0.0f, 0.0f, tz, 0.0f},
  };
}

simd::float4x4 makeTranslation(float x, float y, float z) {
  return simd::float4x4{
      simd::float4{1.0f, 0.0f, 0.0f, 0.0f},
      simd::float4{0.0f, 1.0f, 0.0f, 0.0f},
      simd::float4{0.0f, 0.0f, 1.0f, 0.0f},
      simd::float4{x, y, z, 1.0f},
  };
}

simd::float4x4 makeRotationX(float radians) {
  float c = std::cos(radians);
  float s = std::sin(radians);
  return simd::float4x4{
      simd::float4{1.0f, 0.0f, 0.0f, 0.0f},
      simd::float4{0.0f, c, s, 0.0f},
      simd::float4{0.0f, -s, c, 0.0f},
      simd::float4{0.0f, 0.0f, 0.0f, 1.0f},
  };
}

simd::float4x4 makeRotationY(float radians) {
  float c = std::cos(radians);
  float s = std::sin(radians);
  return simd::float4x4{
      simd::float4{c, 0.0f, -s, 0.0f},
      simd::float4{0.0f, 1.0f, 0.0f, 0.0f},
      simd::float4{s, 0.0f, c, 0.0f},
      simd::float4{0.0f, 0.0f, 0.0f, 1.0f},
  };
}

}  // namespace

@interface BoxRenderer : NSObject <MTKViewDelegate>
@property(nonatomic, strong) id<MTLDevice> device;
@property(nonatomic, strong) id<MTLCommandQueue> commandQueue;
@property(nonatomic, strong) id<MTLRenderPipelineState> pipelineState;
@property(nonatomic, strong) id<MTLDepthStencilState> depthState;
@property(nonatomic, strong) id<MTLBuffer> vertexBuffer;
@property(nonatomic, strong) id<MTLBuffer> indexBuffer;
@property(nonatomic, assign) double startTime;
@property(nonatomic, assign) float aspect;
- (instancetype)initWithMetalKitView:(MTKView*)view;
@end

@implementation BoxRenderer

- (instancetype)initWithMetalKitView:(MTKView*)view {
  self = [super init];
  if (!self) return nil;

  _device = view.device;
  _commandQueue = [_device newCommandQueue];
  _startTime = CACurrentMediaTime();
  _aspect = 800.0f / 600.0f;

  // Build unit cube geometry (24 vertices with per-face normals & colors).
  constexpr float h = 0.5f;
  const simd::float3 red{0.92f, 0.32f, 0.32f};
  const simd::float3 green{0.30f, 0.80f, 0.45f};
  const simd::float3 blue{0.28f, 0.55f, 0.95f};
  const simd::float3 yellow{0.96f, 0.82f, 0.25f};
  const simd::float3 cyan{0.25f, 0.82f, 0.85f};
  const simd::float3 magenta{0.85f, 0.35f, 0.82f};

  const Vertex vertices[24] = {
      // +Z (front)
      {{-h, -h, h}, {0, 0, 1}, red},
      {{h, -h, h}, {0, 0, 1}, red},
      {{h, h, h}, {0, 0, 1}, red},
      {{-h, h, h}, {0, 0, 1}, red},
      // -Z (back)
      {{h, -h, -h}, {0, 0, -1}, cyan},
      {{-h, -h, -h}, {0, 0, -1}, cyan},
      {{-h, h, -h}, {0, 0, -1}, cyan},
      {{h, h, -h}, {0, 0, -1}, cyan},
      // +X (right)
      {{h, -h, h}, {1, 0, 0}, green},
      {{h, -h, -h}, {1, 0, 0}, green},
      {{h, h, -h}, {1, 0, 0}, green},
      {{h, h, h}, {1, 0, 0}, green},
      // -X (left)
      {{-h, -h, -h}, {-1, 0, 0}, magenta},
      {{-h, -h, h}, {-1, 0, 0}, magenta},
      {{-h, h, h}, {-1, 0, 0}, magenta},
      {{-h, h, -h}, {-1, 0, 0}, magenta},
      // +Y (top)
      {{-h, h, h}, {0, 1, 0}, blue},
      {{h, h, h}, {0, 1, 0}, blue},
      {{h, h, -h}, {0, 1, 0}, blue},
      {{-h, h, -h}, {0, 1, 0}, blue},
      // -Y (bottom)
      {{-h, -h, -h}, {0, -1, 0}, yellow},
      {{h, -h, -h}, {0, -1, 0}, yellow},
      {{h, -h, h}, {0, -1, 0}, yellow},
      {{-h, -h, h}, {0, -1, 0}, yellow},
  };

  uint16_t indices[36];
  for (uint16_t face = 0; face < 6; ++face) {
    uint16_t base = face * 4;
    indices[face * 6 + 0] = base + 0;
    indices[face * 6 + 1] = base + 1;
    indices[face * 6 + 2] = base + 2;
    indices[face * 6 + 3] = base + 0;
    indices[face * 6 + 4] = base + 2;
    indices[face * 6 + 5] = base + 3;
  }

  _vertexBuffer = [_device newBufferWithBytes:vertices
                                       length:sizeof(vertices)
                                      options:MTLResourceStorageModeShared];
  _indexBuffer = [_device newBufferWithBytes:indices
                                      length:sizeof(indices)
                                     options:MTLResourceStorageModeShared];

  // Compile shaders.
  NSError* error = nil;
  id<MTLLibrary> library = [_device newLibraryWithSource:kShaderSource
                                                 options:nil
                                                   error:&error];
  if (!library) {
    std::fprintf(stderr, "Failed to compile Metal shaders: %s\n",
                 error.localizedDescription.UTF8String);
    return nil;
  }

  MTLVertexDescriptor* vertexDesc = [MTLVertexDescriptor vertexDescriptor];
  vertexDesc.attributes[0].format = MTLVertexFormatFloat3;
  vertexDesc.attributes[0].offset = offsetof(Vertex, position);
  vertexDesc.attributes[0].bufferIndex = 0;
  vertexDesc.attributes[1].format = MTLVertexFormatFloat3;
  vertexDesc.attributes[1].offset = offsetof(Vertex, normal);
  vertexDesc.attributes[1].bufferIndex = 0;
  vertexDesc.attributes[2].format = MTLVertexFormatFloat3;
  vertexDesc.attributes[2].offset = offsetof(Vertex, color);
  vertexDesc.attributes[2].bufferIndex = 0;
  vertexDesc.layouts[0].stride = sizeof(Vertex);

  MTLRenderPipelineDescriptor* pipeDesc =
      [[MTLRenderPipelineDescriptor alloc] init];
  pipeDesc.vertexFunction = [library newFunctionWithName:@"vertex_main"];
  pipeDesc.fragmentFunction = [library newFunctionWithName:@"fragment_main"];
  pipeDesc.vertexDescriptor = vertexDesc;
  pipeDesc.colorAttachments[0].pixelFormat = view.colorPixelFormat;
  pipeDesc.depthAttachmentPixelFormat = view.depthStencilPixelFormat;
  pipeDesc.rasterSampleCount = view.sampleCount;

  _pipelineState = [_device newRenderPipelineStateWithDescriptor:pipeDesc
                                                           error:&error];
  if (!_pipelineState) {
    std::fprintf(stderr, "Failed to create pipeline state: %s\n",
                 error.localizedDescription.UTF8String);
    return nil;
  }

  MTLDepthStencilDescriptor* depthDesc =
      [[MTLDepthStencilDescriptor alloc] init];
  depthDesc.depthCompareFunction = MTLCompareFunctionLess;
  depthDesc.depthWriteEnabled = YES;
  _depthState = [_device newDepthStencilStateWithDescriptor:depthDesc];

  return self;
}

- (void)mtkView:(MTKView*)view drawableSizeWillChange:(CGSize)size {
  if (size.height > 0) {
    _aspect = static_cast<float>(size.width / size.height);
  }
}

- (void)drawInMTKView:(MTKView*)view {
  MTLRenderPassDescriptor* passDesc = view.currentRenderPassDescriptor;
  id<CAMetalDrawable> drawable = view.currentDrawable;
  if (!passDesc || !drawable) return;

  float t = static_cast<float>(CACurrentMediaTime() - _startTime);
  simd::float4x4 model = makeRotationY(t * 0.9f) * makeRotationX(t * 0.6f);
  simd::float4x4 viewMat = makeTranslation(0.0f, 0.0f, -3.0f);
  simd::float4x4 proj =
      makePerspective(static_cast<float>(M_PI) / 3.0f, _aspect, 0.1f, 100.0f);

  Uniforms uniforms;
  uniforms.model = model;
  uniforms.mvp = proj * viewMat * model;

  id<MTLCommandBuffer> cmdBuf = [_commandQueue commandBuffer];
  id<MTLRenderCommandEncoder> encoder =
      [cmdBuf renderCommandEncoderWithDescriptor:passDesc];

  [encoder setRenderPipelineState:_pipelineState];
  [encoder setDepthStencilState:_depthState];
  [encoder setCullMode:MTLCullModeBack];
  [encoder setFrontFacingWinding:MTLWindingCounterClockwise];

  [encoder setVertexBuffer:_vertexBuffer offset:0 atIndex:0];
  [encoder setVertexBytes:&uniforms length:sizeof(uniforms) atIndex:1];
  [encoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                      indexCount:36
                       indexType:MTLIndexTypeUInt16
                     indexBuffer:_indexBuffer
               indexBufferOffset:0];

  [encoder endEncoding];
  [cmdBuf presentDrawable:drawable];
  [cmdBuf commit];
}

@end

@interface AppDelegate : NSObject <NSApplicationDelegate>
@property(nonatomic, strong) NSWindow* window;
@property(nonatomic, strong) BoxRenderer* renderer;
@end

@implementation AppDelegate

- (void)applicationDidFinishLaunching:(NSNotification*)notification {
  id<MTLDevice> device = MTLCreateSystemDefaultDevice();
  if (!device) {
    std::fprintf(stderr, "No Metal GPU device available.\n");
    [NSApp terminate:nil];
    return;
  }
  std::printf("Rendering spinning 3D box on Metal device: %s\n",
              device.name.UTF8String);

  NSRect frame = NSMakeRect(0, 0, 800, 600);
  NSWindowStyleMask style = NSWindowStyleMaskTitled |
                            NSWindowStyleMaskClosable |
                            NSWindowStyleMaskResizable |
                            NSWindowStyleMaskMiniaturizable;
  _window = [[NSWindow alloc] initWithContentRect:frame
                                        styleMask:style
                                          backing:NSBackingStoreBuffered
                                            defer:NO];
  _window.title =
      [NSString stringWithFormat:@"Metal Spinning 3D Box (%@)", device.name];
  [_window center];

  MTKView* view = [[MTKView alloc] initWithFrame:frame device:device];
  view.colorPixelFormat = MTLPixelFormatBGRA8Unorm;
  view.depthStencilPixelFormat = MTLPixelFormatDepth32Float;
  view.sampleCount = 4;
  view.clearColor = MTLClearColorMake(0.10, 0.12, 0.16, 1.0);
  view.preferredFramesPerSecond = 60;

  _renderer = [[BoxRenderer alloc] initWithMetalKitView:view];
  if (!_renderer) {
    [NSApp terminate:nil];
    return;
  }
  view.delegate = _renderer;
  [_renderer mtkView:view drawableSizeWillChange:view.drawableSize];

  _window.contentView = view;
  [_window makeKeyAndOrderFront:nil];
  [NSApp activateIgnoringOtherApps:YES];

  // Allow Esc to close the window cleanly.
  [NSEvent addLocalMonitorForEventsMatchingMask:NSEventMaskKeyDown
                                        handler:^NSEvent*(NSEvent* event) {
                                          if (event.keyCode == 53) {  // Escape
                                            [NSApp terminate:nil];
                                            return nil;
                                          }
                                          return event;
                                        }];
}

- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication*)sender {
  return YES;
}

@end

int main(int argc, const char* argv[]) {
  @autoreleasepool {
    NSApplication* app = [NSApplication sharedApplication];
    [app setActivationPolicy:NSApplicationActivationPolicyRegular];

    // Minimal menu bar so Cmd+Q quits normally.
    NSMenu* menubar = [[NSMenu alloc] init];
    NSMenuItem* appMenuItem = [[NSMenuItem alloc] init];
    [menubar addItem:appMenuItem];
    [app setMainMenu:menubar];
    NSMenu* appMenu = [[NSMenu alloc] init];
    NSMenuItem* quitItem = [[NSMenuItem alloc] initWithTitle:@"Quit"
                                                      action:@selector(terminate:)
                                               keyEquivalent:@"q"];
    [appMenu addItem:quitItem];
    [appMenuItem setSubmenu:appMenu];

    AppDelegate* delegate = [[AppDelegate alloc] init];
    app.delegate = delegate;
    [app run];
  }
  return 0;
}
