// LAZ reading for the offline tools (bin/blind_passage_replay): the storage
// adapter's second LASzip user next to laz_encoder.cpp.
#include "adapters/storage/laz_reader.h"

#include <dll/laszip_api.h>

namespace dlidar
{
    bool ReadLazPoints(const std::string &path, const std::function<void(const LazPoint &)> &each, std::string &error)
    {
        laszip_POINTER reader = nullptr;
        if (laszip_create(&reader))
        {
            error = "LASzip: cannot create a reader";
            return false;
        }
        auto fail = [&](const std::string &what) {
            laszip_CHAR *msg = nullptr;
            laszip_get_error(reader, &msg);
            error = what + (msg ? std::string(": ") + msg : std::string());
            laszip_destroy(reader);
            return false;
        };
        laszip_BOOL compressed = 0;
        if (laszip_open_reader(reader, path.c_str(), &compressed))
            return fail("cannot open " + path);
        laszip_header *header = nullptr;
        laszip_point *point = nullptr;
        if (laszip_get_header_pointer(reader, &header) || laszip_get_point_pointer(reader, &point))
            return fail("cannot read the header of " + path);
        uint64_t count = header->number_of_point_records;
        if (header->version_minor >= 4 && header->extended_number_of_point_records)
            count = header->extended_number_of_point_records;
        laszip_F64 c[3];
        for (uint64_t i = 0; i < count; i++)
        {
            if (laszip_read_point(reader) || laszip_get_coordinates(reader, c))
                return fail("cannot read point " + std::to_string(i) + " of " + path);
            each(LazPoint{c[0], c[1], c[2], point->gps_time});
        }
        laszip_close_reader(reader);
        laszip_destroy(reader);
        return true;
    }
}
