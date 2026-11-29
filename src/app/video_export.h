// Offline video export: steps a private engine and a private 3D renderer frame by frame and writes
// the picture (H.264) and the simulated sound (AAC) to an MP4 file with Windows Media Foundation.
#pragma once
#include <memory>
#include <string>

#include "../core/midi_file.h"
#include "../core/offline.h"
#include "../core/params.h"
#include "renderer3d.h"

struct VideoJob {
    std::shared_ptr<phy::Song> song;
    phy::Params params;
    Camera cam;
    SceneInput scene;            // display flags (p / f are filled in by the exporter)
    double startSec = 0;         // song time where the video starts
    double endSec = -1;          // song time where the performance is cut (< 0: end of the song)
    double prerollSec = 3.0;     // simulated (not recorded) before the start, so notes already sounding ring on
    double tailSec = 3.0;        // recorded after the end with the keys released; faded out
    int width = 1920, height = 1080, fps = 30;
    bool supersample = true;     // render at 2x and filter down (anti-aliasing)
    std::wstring outPath;
};

// runs on the calling thread (start it on a worker); progress / cancel / result through st
bool exportVideo(const VideoJob& job, phy::RenderStatus& st);
