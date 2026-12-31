#import "AmpEngineBridge.h"

#include "demo_guitar.h"
#include "ls_api.h"

@implementation AmpEngineBridge {
    ls_amp* _amp;
    ls::DemoGuitar _demo;
}

- (instancetype)init {
    self = [super init];
    if (self) {
        _amp = ls_amp_create();
        ls_amp_prepare(_amp, 48000.0, 1024);
        _demo.prepare(48000.0);
    }
    return self;
}

- (void)dealloc {
    ls_amp_destroy(_amp);
}

- (BOOL)prepareWithSampleRate:(double)sampleRate maxFrames:(int)maxFrames {
    _demo.prepare(sampleRate);
    return ls_amp_prepare(_amp, sampleRate, maxFrames) == 1;
}

- (void)reset {
    ls_amp_reset(_amp);
    _demo.reset();
}

- (void)processInput:(const float*)input left:(float*)left right:(float*)right frames:(int)frames {
    ls_amp_process(_amp, input, left, right, frames);
}

- (void)setParam:(int)param value:(float)value {
    ls_amp_set_param(_amp, param, value);
}

- (float)param:(int)param {
    return ls_amp_get_param(_amp, param);
}

- (BOOL)loadFactoryIR:(int)factoryId {
    return ls_amp_load_factory_ir(_amp, factoryId) == 1;
}

- (BOOL)loadIRWav:(NSString*)path {
    return ls_amp_load_ir_wav(_amp, path.fileSystemRepresentation) == 1;
}

- (NSString*)irName {
    return [NSString stringWithUTF8String:ls_amp_ir_name(_amp)];
}

- (float)inputPeak { return ls_amp_input_peak(_amp); }
- (float)outputPeak { return ls_amp_output_peak(_amp); }

- (void)startDemo { _demo.startRiff(); }
- (void)stopDemo { _demo.stop(); }
- (BOOL)demoPlaying { return _demo.playing(); }
- (float)nextDemoSample { return _demo.process(); }

@end
