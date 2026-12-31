#import "LeadStackAudioUnit.h"
#import "AmpEngineBridge.h"

#include "ls_api.h"

@implementation LeadStackAudioUnit {
    AmpEngineBridge* _engine;
    AUAudioUnitBus* _inputBus;
    AUAudioUnitBus* _outputBus;
    AUAudioUnitBusArray* _inputBusArray;
    AUAudioUnitBusArray* _outputBusArray;
    AUParameterTree* _tree;
    AUAudioUnitPreset* _currentPreset;
    NSArray<AUAudioUnitPreset*>* _factoryPresets;
}

static AUParameter* makeParam(NSString* ident, NSString* name, AudioUnitParameterID addr,
                              float min, float max, float def, AudioUnitParameterUnit unit) {
    AUParameter* p = [AUParameterTree createParameterWithIdentifier:ident
                                                             name:name
                                                          address:addr
                                                              min:min
                                                              max:max
                                                             unit:unit
                                                         unitName:nil
                                                            flags:kAudioUnitParameterFlag_IsReadable | kAudioUnitParameterFlag_IsWritable
                                                     valueStrings:nil
                                              dependentParameters:nil];
    p.value = def;
    return p;
}

- (instancetype)initWithComponentDescription:(AudioComponentDescription)componentDescription
                                     options:(AudioComponentInstantiationOptions)options
                                       error:(NSError**)outError {
    self = [super initWithComponentDescription:componentDescription options:options error:outError];
    if (!self) return nil;

    _engine = [AmpEngineBridge new];
    AVAudioFormat* format = [[AVAudioFormat alloc] initStandardFormatWithSampleRate:48000 channels:2];
    _inputBus = [[AUAudioUnitBus alloc] initWithFormat:format error:outError];
    _outputBus = [[AUAudioUnitBus alloc] initWithFormat:format error:outError];
    if (!_inputBus || !_outputBus) return nil;
    _inputBus.maximumChannelCount = 2;
    _outputBus.maximumChannelCount = 2;
    _inputBusArray = [[AUAudioUnitBusArray alloc] initWithAudioUnit:self busType:AUAudioUnitBusTypeInput busses:@[_inputBus]];
    _outputBusArray = [[AUAudioUnitBusArray alloc] initWithAudioUnit:self busType:AUAudioUnitBusTypeOutput busses:@[_outputBus]];

    NSArray* params = @[
        makeParam(@"input", @"Input", LS_PARAM_INPUT, -20, 20, 0, kAudioUnitParameterUnit_Decibels),
        makeParam(@"gain", @"Gain", LS_PARAM_GAIN, 0, 1, 0.72f, kAudioUnitParameterUnit_Generic),
        makeParam(@"bass", @"Bass", LS_PARAM_BASS, 0, 1, 0.55f, kAudioUnitParameterUnit_Generic),
        makeParam(@"mid", @"Mid", LS_PARAM_MID, 0, 1, 0.35f, kAudioUnitParameterUnit_Generic),
        makeParam(@"treble", @"Treble", LS_PARAM_TREBLE, 0, 1, 0.62f, kAudioUnitParameterUnit_Generic),
        makeParam(@"resonance", @"Resonance", LS_PARAM_RESONANCE, 0, 1, 0.45f, kAudioUnitParameterUnit_Generic),
        makeParam(@"presence", @"Presence", LS_PARAM_PRESENCE, 0, 1, 0.55f, kAudioUnitParameterUnit_Generic),
        makeParam(@"master", @"Master", LS_PARAM_MASTER, 0, 1, 0.45f, kAudioUnitParameterUnit_Generic),
        makeParam(@"gate", @"Gate", LS_PARAM_GATE, 0, 1, 0.18f, kAudioUnitParameterUnit_Generic),
        makeParam(@"channel", @"Channel", LS_PARAM_CHANNEL, 0, 1, 1, kAudioUnitParameterUnit_Boolean),
        makeParam(@"cab", @"Cab", LS_PARAM_CAB, 0, 1, 1, kAudioUnitParameterUnit_Boolean),
        makeParam(@"irLow", @"IR Low Cut", LS_PARAM_IR_LOWCUT, 20, 400, 70, kAudioUnitParameterUnit_Hertz),
        makeParam(@"irHigh", @"IR High Cut", LS_PARAM_IR_HIGHCUT, 2000, 16000, 6500, kAudioUnitParameterUnit_Hertz),
    ];
    _tree = [AUParameterTree createTreeWithChildren:params];

    __weak LeadStackAudioUnit* weakSelf = self;
    _tree.implementorValueObserver = ^(AUParameter* param, AUValue value) {
        [weakSelf.engineProxy setParam:(int)param.address value:value];
    };
    _tree.implementorValueProvider = ^AUValue(AUParameter* param) {
        return [weakSelf.engineProxy param:(int)param.address];
    };

    _factoryPresets = @[ [AUAudioUnitPreset new], [AUAudioUnitPreset new], [AUAudioUnitPreset new] ];
    _factoryPresets[0].number = 0; _factoryPresets[0].name = @"Lead Tight";
    _factoryPresets[1].number = 1; _factoryPresets[1].name = @"Lead Scooped";
    _factoryPresets[2].number = 2; _factoryPresets[2].name = @"Rhythm Crunch";
    _currentPreset = _factoryPresets[0];
    self.maximumFramesToRender = 4096;
    return self;
}

- (AmpEngineBridge*)engineProxy { return _engine; }

- (AUAudioUnitBusArray*)inputBusses { return _inputBusArray; }
- (AUAudioUnitBusArray*)outputBusses { return _outputBusArray; }
- (NSArray<NSNumber*>*)channelCapabilities {
    // mono->mono, mono->stereo, stereo->stereo
    return @[ @1, @1, @1, @2, @2, @2 ];
}
- (AUParameterTree*)parameterTree { return _tree; }
- (NSArray<AUAudioUnitPreset*>*)factoryPresets { return _factoryPresets; }

- (AUAudioUnitPreset*)currentPreset { return _currentPreset; }
- (void)setCurrentPreset:(AUAudioUnitPreset*)currentPreset {
    if (!currentPreset || currentPreset.number < 0) return;
    _currentPreset = currentPreset;
    switch (currentPreset.number) {
        case 1:
            [_engine setParam:LS_PARAM_CHANNEL value:1];
            [_engine setParam:LS_PARAM_GAIN value:0.82f];
            [_engine setParam:LS_PARAM_BASS value:0.62f];
            [_engine setParam:LS_PARAM_MID value:0.22f];
            [_engine setParam:LS_PARAM_TREBLE value:0.70f];
            break;
        case 2:
            [_engine setParam:LS_PARAM_CHANNEL value:0];
            [_engine setParam:LS_PARAM_GAIN value:0.48f];
            [_engine setParam:LS_PARAM_BASS value:0.50f];
            [_engine setParam:LS_PARAM_MID value:0.55f];
            [_engine setParam:LS_PARAM_TREBLE value:0.50f];
            break;
        default:
            [_engine setParam:LS_PARAM_CHANNEL value:1];
            [_engine setParam:LS_PARAM_GAIN value:0.72f];
            [_engine setParam:LS_PARAM_BASS value:0.55f];
            [_engine setParam:LS_PARAM_MID value:0.35f];
            [_engine setParam:LS_PARAM_TREBLE value:0.62f];
            break;
    }
    for (AUParameter* p in _tree.allParameters) {
        p.value = [_engine param:(int)p.address];
    }
}

- (BOOL)allocateRenderResourcesAndReturnError:(NSError**)outError {
    if (![super allocateRenderResourcesAndReturnError:outError]) return NO;
    const double sr = _outputBus.format.sampleRate;
    [_engine prepareWithSampleRate:sr maxFrames:(int)self.maximumFramesToRender];
    return YES;
}

- (void)deallocateRenderResources {
    [super deallocateRenderResources];
}

- (AUInternalRenderBlock)internalRenderBlock {
    AmpEngineBridge* engine = _engine;
    return ^AUAudioUnitStatus(AudioUnitRenderActionFlags* actionFlags,
                              const AudioTimeStamp* timestamp,
                              AVAudioFrameCount frameCount,
                              NSInteger outputBusNumber,
                              AudioBufferList* outputData,
                              const AURenderEvent* realtimeEventListHead,
                              AURenderPullInputBlock pullInputBlock) {
        (void)actionFlags; (void)outputBusNumber;
        if (!pullInputBlock) return kAudioUnitErr_NoConnection;

        AudioBufferList* inPlace = outputData;
        AUAudioUnitStatus err = pullInputBlock(actionFlags, timestamp, frameCount, 0, inPlace);
        if (err != noErr) return err;

        // Apply parameter ramps / events immediately.
        const AURenderEvent* event = realtimeEventListHead;
        while (event) {
            if (event->head.eventType == AURenderEventParameter) {
                [engine setParam:(int)event->parameter.parameterAddress value:event->parameter.value];
            }
            event = event->head.next;
        }

        float* left = (float*)outputData->mBuffers[0].mData;
        float* right = outputData->mNumberBuffers > 1 ? (float*)outputData->mBuffers[1].mData : left;
        if (!left) return noErr;

        // Mix stereo input to mono DI.
        const int n = (int)frameCount;
        float mono[4096];
        const int frames = n > 4096 ? 4096 : n;
        if (n > 4096) return kAudioUnitErr_TooManyFramesToProcess;
        float* inL = left;
        float* inR = right;
        for (int i = 0; i < frames; ++i) {
            mono[i] = 0.5f * (inL[i] + inR[i]);
        }
        [engine processInput:mono left:left right:right frames:frames];
        return noErr;
    };
}

@end
