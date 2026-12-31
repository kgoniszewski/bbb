#import "AudioUnitViewController.h"
#import "LeadStackAudioUnit.h"
#import <AppKit/AppKit.h>

@implementation AudioUnitViewController {
    AUAudioUnit* _audioUnit;
}

- (AUAudioUnit*)createAudioUnitWithComponentDescription:(AudioComponentDescription)desc
                                                 error:(NSError**)error {
    _audioUnit = [[LeadStackAudioUnit alloc] initWithComponentDescription:desc error:error];
    return _audioUnit;
}

- (void)loadView {
    NSView* view = [[NSView alloc] initWithFrame:NSMakeRect(0, 0, 420, 140)];
    NSTextField* title = [NSTextField labelWithString:@"Lead Stack"];
    title.font = [NSFont boldSystemFontOfSize:18];
    NSTextField* sub = [NSTextField labelWithString:@"High-gain amp  ·  cabinet IR"];
    title.translatesAutoresizingMaskIntoConstraints = NO;
    sub.translatesAutoresizingMaskIntoConstraints = NO;
    [view addSubview:title];
    [view addSubview:sub];
    [NSLayoutConstraint activateConstraints:@[
        [title.centerXAnchor constraintEqualToAnchor:view.centerXAnchor],
        [title.centerYAnchor constraintEqualToAnchor:view.centerYAnchor constant:-10],
        [sub.centerXAnchor constraintEqualToAnchor:view.centerXAnchor],
        [sub.topAnchor constraintEqualToAnchor:title.bottomAnchor constant:6],
    ]];
    self.view = view;
    self.preferredContentSize = NSMakeSize(420, 140);
}

@end
