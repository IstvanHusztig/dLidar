// LAZ encoding of the points temp file, and LAZ reading for the offline tools
// (laz_reader.h): the only code that sees LASzip.
#include "adapters/storage/laz_encoder.h"
#include "adapters/storage/laz_reader.h"

#include "adapters/storage/recording_files.h"
#include "adapters/storage/store_on_card.h"

#include <dll/laszip_api.h>

#include <limits>

namespace dlidar
{
    namespace
    {
        // The LAZ extra bytes of recording format 2, in record order. LASzip writes
        // the standard Extra Bytes VLR; readers that don't know them see the plain
        // LAS 1.2 / point format 1 fields unchanged. Names are the same for every
        // sensor; the descriptions (at most 31 characters) come from the
        // sensor's RecordingProfile.
        struct LazExtraAttribute
        {
            laszip_U32 type; // LASzip attribute type: 2 = uint16, 4 = uint32, 8 = float32
            const char *name;
        };
        const LazExtraAttribute kLazExtraAttributes[] = {
            {8, "range"}, {2, "raw_range"}, {2, "sample_index"}, {4, "packet_seq"}, {8, "alpha"}, {8, "theta"},
        };
        static_assert(sizeof kLazExtraAttributes / sizeof kLazExtraAttributes[0] ==
                          sizeof RecordingProfile::extra_byte_descriptions / sizeof(const char *),
                      "one description per extra byte");
        const laszip_U16 kLazExtraBytes = 20;


        // Encodes `count` points starting at record `first` of the temp file into a
        // LAS 1.2 / point format 1 LAZ file, with the format 2 extra bytes if the
        // temp file has them. The header needs the bounds before any point is
        // written, so the range is read twice.
        inline bool WriteLazChunk(std::ifstream &in, const PointsTempLayout &layout, const RecordingProfile &profile,
                                  uint64_t first, uint64_t count, const std::string &laz_path)
        {
            const size_t kBlock = 65536;
            std::vector<PointRecord> block(kBlock);
            std::vector<PointDLidarV1> v1;
            const std::streamoff start = (std::streamoff)(layout.data_offset + first * layout.record_size);

            double min_x = std::numeric_limits<double>::max(), max_x = std::numeric_limits<double>::lowest();
            double min_y = min_x, max_y = max_x, min_z = min_x, max_z = max_x;
            in.clear();
            in.seekg(start);
            for (uint64_t done = 0; done < count;)
            {
                size_t n = (size_t)std::min<uint64_t>(kBlock, count - done);
                if (!ReadPointsTempRecords(in, layout, n, block.data(), v1))
                    return false;
                for (size_t i = 0; i < n; i++)
                {
                    min_x = std::min(min_x, (double)block[i].x);
                    max_x = std::max(max_x, (double)block[i].x);
                    min_y = std::min(min_y, (double)block[i].y);
                    max_y = std::max(max_y, (double)block[i].y);
                    min_z = std::min(min_z, (double)block[i].z);
                    max_z = std::max(max_z, (double)block[i].z);
                }
                done += n;
            }

            // Confidence/range filtering can legitimately remove the entire cloud.
            if (count == 0)
            {
                min_x = max_x = min_y = max_y = min_z = max_z = 0;
            }

            laszip_POINTER laszip_writer;
            if (laszip_create(&laszip_writer))
            {
                std::cerr << "DLL ERROR: creating laszip writer\n";
                return false;
            }

            laszip_header *header;
            if (laszip_get_header_pointer(laszip_writer, &header))
            {
                std::cerr << "DLL ERROR: getting header pointer\n";
                laszip_destroy(laszip_writer);
                return false;
            }

            header->file_source_ID = 4711;
            header->global_encoding = (1 << 0);
            header->version_major = 1;
            header->version_minor = 2;
            header->point_data_format = 1;
            header->point_data_record_length = 28;
            header->x_scale_factor = kLazCoordinateScale;
            header->y_scale_factor = kLazCoordinateScale;
            header->z_scale_factor = kLazCoordinateScale;
            header->number_of_point_records = (laszip_U32)count;
            header->number_of_points_by_return[0] = (laszip_U32)count;
            header->max_x = max_x;
            header->min_x = min_x;
            header->max_y = max_y;
            header->min_y = min_y;
            header->max_z = max_z;
            header->min_z = min_z;

            if (layout.extra)
            {
                for (size_t i = 0; i < sizeof kLazExtraAttributes / sizeof kLazExtraAttributes[0]; i++)
                {
                    const LazExtraAttribute &a = kLazExtraAttributes[i];
                    if (laszip_add_attribute(laszip_writer, a.type, a.name, profile.extra_byte_descriptions[i], 1.0, 0.0))
                    {
                        std::cerr << "DLL ERROR: adding extra bytes attribute " << a.name << "\n";
                        laszip_destroy(laszip_writer);
                        return false;
                    }
                }
                header->point_data_record_length = 28 + kLazExtraBytes;
                memset(header->generating_software, 0, sizeof header->generating_software);
                snprintf(header->generating_software, sizeof header->generating_software, "dLidar recording format %d",
                         layout.format_version);
                laszip_preserve_generating_software(laszip_writer, 1);
            }
            if (layout.format_version >= 3)
            {
                memset(header->system_identifier, 0, sizeof header->system_identifier);
                snprintf(header->system_identifier, sizeof header->system_identifier, "%s", profile.las_system_identifier);
            }

            if (laszip_open_writer(laszip_writer, laz_path.c_str(), 1))
            {
                std::cerr << "DLL ERROR: opening laszip writer for " << laz_path << "\n";
                laszip_destroy(laszip_writer);
                return false;
            }

            laszip_point *laszipPoint;
            bool ok = !laszip_get_point_pointer(laszip_writer, &laszipPoint);
            if (ok && layout.extra && laszipPoint->num_extra_bytes != kLazExtraBytes)
            {
                std::cerr << "DLL ERROR: LAZ point has " << laszipPoint->num_extra_bytes << " extra bytes, expected "
                          << kLazExtraBytes << "\n";
                ok = false;
            }

            in.clear();
            in.seekg(start);
            laszip_F64 coordinates[3];
            for (uint64_t done = 0; ok && done < count;)
            {
                size_t n = (size_t)std::min<uint64_t>(kBlock, count - done);
                if (!ReadPointsTempRecords(in, layout, n, block.data(), v1))
                {
                    ok = false;
                    break;
                }
                for (size_t i = 0; i < n; i++)
                {
                    const PointRecord &pt = block[i];
                    laszipPoint->intensity = pt.intensity;
                    laszipPoint->gps_time = pt.time;
                    laszipPoint->user_data = pt.ring;
                    if (layout.extra)
                        PackLazExtraBytes(pt, laszipPoint->extra_bytes);

                    coordinates[0] = pt.x;
                    coordinates[1] = pt.y;
                    coordinates[2] = pt.z;

                    if (laszip_set_coordinates(laszip_writer, coordinates) || laszip_write_point(laszip_writer))
                    {
                        std::cerr << "DLL ERROR: Failed writing point during packaging.\n";
                        ok = false;
                        break;
                    }
                }
                done += n;
            }

            if (laszip_close_writer(laszip_writer))
            {
                std::cerr << "DLL ERROR: closing laszip writer\n";
                ok = false;
            }
            laszip_destroy(laszip_writer);
            return ok;
        }
    }

    void PackLazExtraBytes(const PointRecord &pt, unsigned char *out)
    {
        memcpy(out + 0, &pt.range, 4);
        memcpy(out + 4, &pt.raw_range, 2);
        memcpy(out + 6, &pt.sample_index, 2);
        memcpy(out + 8, &pt.packet_seq, 4);
        memcpy(out + 12, &pt.alpha, 4);
        memcpy(out + 16, &pt.theta, 4);
    }

    // Turns the complete LAZ `part_path` into `laz_path` and deletes the points
    // temp file, once the recording is on the card: a power cut before that is
    // recovered from the temp file, which also stays if the card reports an error.
    static bool ReplaceTempByLaz(const std::string &temp_path, const std::string &part_path, const std::string &laz_path,
                                 const std::string &out_dir)
    {
        std::error_code ec;
        auto kept = [&](const std::string &what, const std::string &why) {
            std::cerr << "Error: cannot store " << what << " on the card: " << why << "; " << temp_path
                      << " is kept and will be finalized on the next start." << std::endl;
            return false;
        };
        std::string why;
        if (!StoreFileOnCard(part_path, why))
        {
            std::filesystem::remove(part_path, ec);
            return kept(part_path, why);
        }
        std::filesystem::rename(part_path, laz_path, ec);
        if (ec)
        {
            std::cerr << "Error: cannot rename " << part_path << ": " << ec.message() << std::endl;
            return false;
        }
        if (!StoreFolderOnCard(out_dir, why)) // the rename and the recording's other files
            return kept("the recording in " + out_dir, why);
        std::filesystem::remove(temp_path, ec);
        return true;
    }

    bool FinalizePointsTemp(const std::string &temp_path, const std::string &out_dir, int index,
                            const std::vector<RecordingProfile> &profiles)
    {
        std::error_code ec;
        uint64_t bytes = std::filesystem::file_size(temp_path, ec);
        if (ec)
        {
            std::cerr << "Error: cannot read " << temp_path << ": " << ec.message() << std::endl;
            return false;
        }

        std::ifstream in(temp_path, std::ios::in | std::ios::binary);
        if (!in.is_open())
        {
            std::cerr << "Error: cannot open " << temp_path << std::endl;
            return false;
        }
        PointsTempLayout layout;
        if (!DetectPointsTempLayout(in, bytes, layout))
        {
            std::cerr << "Error: cannot read the header of " << temp_path << std::endl;
            return false;
        }
        const RecordingProfile *profile = FindProfile(profiles, layout.sensor_id);
        if (!profile)
        {
            std::cerr << "Error: " << temp_path << " is from a sensor this build does not know (sensor id "
                      << layout.sensor_id << "); it is kept." << std::endl;
            return false;
        }
        if (!layout.extra)
            std::cout << temp_path << " is from an older dLidar (recording format 1): no extra bytes in the LAZ." << std::endl;

        uint64_t total = (bytes - layout.data_offset) / layout.record_size;
        if ((bytes - layout.data_offset) % layout.record_size)
        {
            std::cerr << "WARNING: ignoring " << (bytes - layout.data_offset) % layout.record_size
                      << " trailing bytes (partial point) in " << temp_path << std::endl;
        }

        std::string laz_path = JoinPath(out_dir, LazName(index));
        std::string part_path = laz_path + ".tmp";
        std::cout << "Packaging " << total << " points into " << laz_path << " ..." << std::endl;
        if (!WriteLazChunk(in, layout, *profile, 0, total, part_path))
        {
            std::cerr << "Error: packaging " << laz_path << " failed; " << temp_path
                      << " is kept and will be finalized on the next start." << std::endl;
            std::filesystem::remove(part_path, ec);
            return false;
        }
        in.close();
        return ReplaceTempByLaz(temp_path, part_path, laz_path, out_dir);
    }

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
