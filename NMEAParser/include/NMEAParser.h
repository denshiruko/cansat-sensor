#pragma once
#include <cstdint>

static constexpr uint8_t GPS_MAX_SAT_USE = 16; // Maximum number of used satellites
static constexpr uint8_t GPS_MAX_SAT_VIEW = 24; // Maximum number of satellites in view

enum class gps_fix_t : uint8_t
{
    GPS_FIX_INVALID, // Not fixed
    GPS_FIX_GPS, // GPS fix
    GPS_FIX_DGPS, // Differential GPS fix
    GPS_FIX_RTK_fix = 4, // RTK fixed
    GPS_FIX_RTK_float, // RTK float
    GPS_FIX_Dead_reckoning, // Dead reckoning
};

enum class gps_fix_mode_t : uint8_t
{
    GPS_MODE_INVALID = 1, // Not fixed
    GPS_MODE_2D, // 2D fix
    GPS_MODE_3D, // 3D fix
};

typedef struct
{
    uint8_t day; // start from 1
    uint8_t month; // start from 1
    uint8_t year; // start from 0, 0 = 2000, 1 = 2001, ...
} gps_date_t;

typedef struct
{
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t centisecond; // 0-99, 0 = 0.00s, 99 = 0.99s
} gps_time_t;

typedef struct
{
    uint8_t num; // Satellite number
    uint8_t elevation; // Satellite elevation
    uint16_t azimuth; // Satellite azimuth
    uint8_t snr; // Signal-to-noise ratio
} gps_satellite_t;

struct gps_t
{
    double latitude; // Latitude in degrees
    double longitude; // Longitude in degrees
    double altitude; // Altitude in meters
    float speed; // Speed in m/s
    float course; // Course over ground in degrees
    float variation; // Magnetic variation in degrees
    float hdop; // Horizontal Dilution of Precision
    float pdop; // Position Dilution of Precision
    float vdop; // Vertical Dilution of Precision
    gps_fix_t fix; // GPS fix status
    gps_fix_mode_t fix_mode; // GPS fix mode
    gps_date_t date; // GPS date, UTC
    gps_time_t time; // GPS time, UTC
    uint8_t num_use_sat; // Number of used satellites
    uint8_t use_sat_id[GPS_MAX_SAT_USE]; // Used satellite IDs
    uint8_t num_sat_view; // Number of satellites in view
    gps_satellite_t view_sat_desc[GPS_MAX_SAT_VIEW]; // Description of satellites in view
    bool is_valid; // Indicates if the GPS data is valid
};

struct NMEA_t
{
    gps_t gps_data;
    bool valid; // Indicates if the NMEA sentence is valid
    char talker_id[3];
    char sentence_type[4];
    uint8_t sat_count; // Total number of sentences for GSV
    uint8_t sat_num;
};

class NMEAParser
{
public:
    NMEAParser();

    bool encode(char c);

    [[nodiscard]] NMEA_t get_nmea_data() const;
    static bool is_same_sentence(const char* sentence, const char* type);

private:
    void reset();

    static inline uint8_t hex2byte(char hi, char lo);
    [[nodiscard]] bool check_check_sum() const;

    bool process_sentence();
    void parse_gga(const char* field[]);
    void parse_gsa(const char* field[]);
    void parse_gsv(const char* field[]);
    void parse_rmc(const char* field[]);
    void parse_gll(const char* field[]);
    void parse_vtg(const char* field[]);

    void parse_time(const char* t);
    void parse_date(const char* d);
    // parse NMEA format latitude and longitude to degree
    static inline double parse_lat_lon(const char* str);

    static inline int8_t parse_lat_dir(char dir);
    static inline int8_t parse_lon_dir(char dir);
    static inline bool parse_valid_status(char status);
    static inline gps_fix_t parse_gps_fix(const char* fix);
    static inline gps_fix_mode_t parse_gps_fix_mode(const char* mode);

    bool is_sentence(const char* id) const;

    enum class ParserState : uint_fast8_t
    {
        WAIT_START,
        IN_DATA,
        IN_CHECKSUM1,
        IN_CHECKSUM2,
        WAIT_CR,
        WAIT_LF
    } state;

    NMEA_t nmea;

    static constexpr uint8_t NMEA_TERM_MAX = 82;
    static constexpr uint8_t NMEA_FIELD_MAX = 20;
    char term[NMEA_TERM_MAX + 1]; // NMEA sentence buffer
    uint8_t term_index; // Current index in the term buffer
    uint8_t parity; // Checksum parity
    char checksum[2]; // Checksum characters

    static constexpr char NMEA_START = '$';
    static constexpr char NMEA_CHECKSUM_SEP = '*';
    static constexpr char DATA_FIELD_SEP = ',';
    static constexpr uint8_t DATA_FIELD_OFFSET = 7;
};
