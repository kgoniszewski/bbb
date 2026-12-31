#import <AudioToolbox/AudioToolbox.h>
#import <AVFAudio/AVFAudio.h>

NS_ASSUME_NONNULL_BEGIN

#define LEADSTACK_AU_TYPE 'aufx'
#define LEADSTACK_AU_SUBTYPE 'LdSt'
#define LEADSTACK_AU_MANUFACTURER 'Lstk'

@interface LeadStackAudioUnit : AUAudioUnit
@end

NS_ASSUME_NONNULL_END
