#pragma once

#include "domain/passage/blind_passage.h"
#include "domain/passage/passage_tracker.h"

namespace dlidar
{
    // One window of the blind-passage detector, as logged (passageNNNN.tsv).
    struct PassageWindowRow
    {
        PassageReading reading; // `points` and `window` only, for a dropped window
        bool dropped = false;   // skipped: the detector was still busy
        bool blind = false;     // inside a blind passage after this window
        double ms = 0;          // time the computation took
    };

    // Where the detector's rows go (openspec blind-passage-warning): written by
    // the detector's own thread, independent of the chunk writer. Each row is
    // written whole when it is made.
    class PassageLog
    {
    public:
        virtual ~PassageLog() = default;
        virtual void AppendWindow(const PassageWindowRow &row) = 0;
        virtual void AppendEvent(const PassageEvent &event) = 0;
    };
}
