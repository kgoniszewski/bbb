#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

@interface AmpEngineBridge : NSObject

- (BOOL)prepareWithSampleRate:(double)sampleRate maxFrames:(int)maxFrames;
- (void)reset;
- (void)processInput:(const float*)input
                left:(float*)left
               right:(float*)right
              frames:(int)frames;

- (void)setParam:(int)param value:(float)value;
- (float)param:(int)param;
- (BOOL)loadFactoryIR:(int)factoryId;
- (BOOL)loadIRWav:(NSString*)path;
- (NSString*)irName;

- (float)inputPeak;
- (float)outputPeak;

- (void)startDemo;
- (void)stopDemo;
- (BOOL)demoPlaying;
- (float)nextDemoSample;

@end

NS_ASSUME_NONNULL_END
