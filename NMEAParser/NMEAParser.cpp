#include "NMEAParser.h"

#include <cstring>
#include <stdexcept>
#include <string>

static int stoi(const char* str)
{
    return static_cast<int>(strtol(str, nullptr, 10));
}

static float stof(const char* str)
{
    return strtof(str, nullptr);
}

static double stod(const char* str)
{
    return strtod(str, nullptr);
}

NMEAParser::NMEAParser(): state(ParserState::WAIT_START), nmea(), term{}, term_index(0), parity(0), checksum{} {}

bool NMEAParser::encode(const char c)
{
    if (term_index < NMEA_TERM_MAX)
    {
        term[term_index++] = c;
    }
    switch (state)
    {
    case ParserState::WAIT_START:
        if (c == NMEA_START)
        {
            state = ParserState::IN_DATA;
        }
        break;
    case ParserState::IN_DATA:
        if (c == NMEA_CHECKSUM_SEP)
        {
            state = ParserState::IN_CHECKSUM1;
            break;
        }
        if (term_index < NMEA_TERM_MAX)
        {
            parity ^= c;
        }
        break;
    case ParserState::IN_CHECKSUM1:
        checksum[0] = c;
        state = ParserState::IN_CHECKSUM2;
        break;
    case ParserState::IN_CHECKSUM2:
        checksum[1] = c;
        state = ParserState::WAIT_CR;
        break;
    case ParserState::WAIT_CR:
        state = c == '\r' ? ParserState::WAIT_LF : ParserState::WAIT_START;
        break;
    case ParserState::WAIT_LF:
        if (c == '\n')
        {
            term[term_index] = '\0';
            nmea.valid = check_check_sum();
            if (nmea.valid)
            {
                process_sentence();
            }
            state = ParserState::WAIT_START;
            term_index = 0;
            parity = 0;
            return nmea.valid;
        }
        break;
    }
    return false;
}

NMEA_t NMEAParser::get_nmea_data() const
{
    return nmea;
}

bool NMEAParser::is_same_sentence(const char* sentence, const char* type)
{
    return std::strncmp(sentence, type, 3) == 0;
}

void NMEAParser::reset()
{
    state = ParserState::WAIT_START;
    nmea = {};
    term[0] = '\0';
    term_index = 0;
    parity = 0;
    checksum[0] = checksum[1] = '\0';
}

uint8_t NMEAParser::hex2byte(const char hi, const char lo)
{
    auto cvt = [](const char h)-> uint8_t
    {
        if (h >= '0' && h <= '9') return h - '0';
        if (h >= 'A' && h <= 'F') return h - 'A' + 10;
        if (h >= 'a' && h <= 'f') return h - 'a' + 10;
        return 0;
    };
    return cvt(hi) << 4 | cvt(lo);
}


bool NMEAParser::check_check_sum() const
{
    const uint8_t cs = hex2byte(checksum[0], checksum[1]);
    return cs == parity;
}

bool NMEAParser::process_sentence()
{
    if (term_index < 7)return false;

    nmea.talker_id[0] = term[1];
    nmea.talker_id[1] = term[2];
    nmea.talker_id[2] = '\0';

    nmea.sentence_type[0] = term[3];
    nmea.sentence_type[1] = term[4];
    nmea.sentence_type[2] = term[5];
    nmea.sentence_type[3] = '\0';

    const char* field[NMEA_FIELD_MAX];
    uint8_t field_index = 0;

    field[field_index++] = term + DATA_FIELD_OFFSET;
    for (uint8_t i = DATA_FIELD_OFFSET; i < term_index && field_index < NMEA_FIELD_MAX; i++)
    {
        if (term[i] == DATA_FIELD_SEP)
        {
            field[field_index++] = term + i + 1;
        }
    }

    if (is_sentence("GGA"))
        parse_gga(field);
    else if (is_sentence("GSA"))
        parse_gsa(field);
    else if (is_sentence("GSV"))
        parse_gsv(field);
    else if (is_sentence("RMC"))
        parse_rmc(field);
    else if (is_sentence("GLL"))
        parse_gll(field);
    else if (is_sentence("VTG"))
        parse_vtg(field);
    else
        // Unsupported sentence type, do nothing
        return false;
    return true;
}

void NMEAParser::parse_gga(const char* field[])
{
    parse_time(field[0]);
    nmea.gps_data.latitude = parse_lat_lon(field[1]);
    nmea.gps_data.latitude *= parse_lat_dir(field[2][0]);
    nmea.gps_data.longitude = parse_lat_lon(field[3]);
    nmea.gps_data.longitude *= parse_lon_dir(field[4][0]);
    nmea.gps_data.fix = parse_gps_fix(field[5]); // Fix quality
    nmea.gps_data.num_use_sat = stoi(field[6]); // Number of satellites used
    nmea.gps_data.hdop = stof(field[7]); // Horizontal dilution of precision
    nmea.gps_data.altitude = stod(field[8]); // Altitude in meters
    nmea.gps_data.altitude += stod(field[10]); // Altitude above ellipsoid
}

void NMEAParser::parse_gsa(const char* field[])
{
    nmea.gps_data.fix_mode = parse_gps_fix_mode(field[1]); // Fix mode
    nmea.gps_data.pdop = stof(field[14]); // Position dilution of precision
    nmea.gps_data.hdop = stof(field[15]); // Horizontal dilution of precision
    nmea.gps_data.vdop = stof(field[16]); // Vertical dilution of precision
    for (uint8_t i = 2; i <= 13; i++)
    {
        nmea.gps_data.use_sat_id[i - 2] = stoi(field[i]); // Used satellite IDs
    }
}

void NMEAParser::parse_gsv(const char* field[])
{
    nmea.sat_count = stoi(field[0]); // Total number of sentences
    nmea.sat_num = stoi(field[1]); // Sentence number
    nmea.gps_data.num_sat_view = stoi(field[2]); // Number of satellites in view
    if (nmea.sat_num == 1)
    {
        std::memset(nmea.gps_data.view_sat_desc, 0, sizeof(nmea.gps_data.view_sat_desc));
    }

    const uint8_t start_array_index = (nmea.sat_num - 1) * 4;
    for (uint8_t i = 0; i < 4; i++)
    {
        const uint8_t current_index = start_array_index + i;
        if (current_index >= nmea.gps_data.num_sat_view)
        {
            // No more satellites in this sentence
            break;
        }

        const uint8_t field_base_index = i * 4 + 3;
        nmea.gps_data.view_sat_desc[current_index].num = stoi(field[field_base_index]);
        nmea.gps_data.view_sat_desc[current_index].elevation = stoi(field[field_base_index + 1]);
        nmea.gps_data.view_sat_desc[current_index].azimuth = stoi(field[field_base_index + 2]);
        nmea.gps_data.view_sat_desc[current_index].snr = stoi(field[field_base_index + 3]);
    }
}

void NMEAParser::parse_rmc(const char* field[])
{
    parse_time(field[0]);
    nmea.gps_data.is_valid = parse_valid_status(field[1][0]);
    nmea.gps_data.latitude = parse_lat_lon(field[2]);
    nmea.gps_data.latitude *= parse_lat_dir(field[3][0]);
    nmea.gps_data.longitude = parse_lat_lon(field[4]);
    nmea.gps_data.longitude *= parse_lon_dir(field[5][0]);
    nmea.gps_data.speed = stof(field[6]) * 1.852f / 3.6f; // Convert speed from knots to m/s
    nmea.gps_data.course = stof(field[7]); // Course over ground in degrees
    parse_date(field[8]);
    nmea.gps_data.variation = stof(field[9]); // Magnetic variation in degrees
}

void NMEAParser::parse_gll(const char* field[])
{
    nmea.gps_data.latitude = parse_lat_lon(field[0]);
    nmea.gps_data.latitude *= parse_lat_dir(field[1][0]);
    nmea.gps_data.longitude = parse_lat_lon(field[2]);
    nmea.gps_data.longitude *= parse_lon_dir(field[3][0]);
    parse_time(field[4]);
    nmea.gps_data.is_valid = parse_valid_status(field[5][0]);
}

void NMEAParser::parse_vtg(const char* field[])
{
    nmea.gps_data.course = stof(field[0]);
    nmea.gps_data.variation = stof(field[2]);
    nmea.gps_data.speed = stof(field[4]) * 1.852f / 3.6f; // Convert speed from knots to m/s
}

void NMEAParser::parse_time(const char* t)
{
    nmea.gps_data.time.hour = (t[0] - '0') * 10 + (t[1] - '0');
    nmea.gps_data.time.minute = (t[2] - '0') * 10 + (t[3] - '0');
    nmea.gps_data.time.second = (t[4] - '0') * 10 + (t[5] - '0');
    nmea.gps_data.time.centisecond = 0;
    if (t[6] == '.')
    {
        nmea.gps_data.time.centisecond = (t[7] - '0') * 10 + (t[8] - '0');
    }
}

void NMEAParser::parse_date(const char* d)
{
    nmea.gps_data.date.day = (d[0] - '0') * 10 + (d[1] - '0');
    nmea.gps_data.date.month = (d[2] - '0') * 10 + (d[3] - '0');
    nmea.gps_data.date.year = (d[4] - '0') * 10 + (d[5] - '0');
}

double NMEAParser::parse_lat_lon(const char* str)
{
    const double ll = stod(str);
    const auto deg = static_cast<uint8_t>(ll / 100);
    const double min = ll - deg * 100;
    return deg + min / 60.0; // Convert to degrees
}

int8_t NMEAParser::parse_lat_dir(const char dir)
{
    if (dir == 'S' || dir == 's') return -1; // South latitude
    return 1; // North latitude
}

int8_t NMEAParser::parse_lon_dir(const char dir)
{
    if (dir == 'W' || dir == 'w') return -1; // West longitude
    return 1; // East longitude
}

bool NMEAParser::parse_valid_status(const char status)
{
    return status == 'A' || status == 'a'; // 'A' for valid, 'V' for invalid
}

gps_fix_t NMEAParser::parse_gps_fix(const char* fix)
{
    switch (stoi(fix))
    {
    case 0:
        return gps_fix_t::GPS_FIX_INVALID;
    case 1:
        return gps_fix_t::GPS_FIX_GPS;
    case 2:
        return gps_fix_t::GPS_FIX_DGPS;
    case 4:
        return gps_fix_t::GPS_FIX_RTK_fix;
    case 5:
        return gps_fix_t::GPS_FIX_RTK_float;
    case 6:
        return gps_fix_t::GPS_FIX_Dead_reckoning;
    default:
        return gps_fix_t::GPS_FIX_INVALID; // Unknown fix type
    }
}

gps_fix_mode_t NMEAParser::parse_gps_fix_mode(const char* mode)
{
    switch (stoi(mode))
    {
    case 1:
        return gps_fix_mode_t::GPS_MODE_INVALID;
    case 2:
        return gps_fix_mode_t::GPS_MODE_2D;
    case 3:
        return gps_fix_mode_t::GPS_MODE_3D;
    default:
        return gps_fix_mode_t::GPS_MODE_INVALID; // Unknown mode
    }
}

bool NMEAParser::is_sentence(const char* id) const
{
    return is_same_sentence(id, nmea.sentence_type);
}
