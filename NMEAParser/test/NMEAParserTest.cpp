#include <cassert>
#include <cfloat>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "../include/NMEAParser.h"

// Helper function to compare two doubles with a tolerance
bool double_equal(const double a, const double b)
{
    using std::abs;
    return abs(a - b) <= DBL_EPSILON * fmax(1.0, fmax(abs(a), abs(b)));
}

bool float_equal(const float a, const float b)
{
    using std::abs, std::max;
    return abs(a - b) <= FLT_EPSILON * fmax(1.0f, max(abs(a), abs(b)));
}

// Helper function to process an NMEA sentence
void process_nmea_sentence(NMEAParser& parser, const std::string& sentence)
{
    for (const char c : sentence)
    {
        parser.encode(c);
    }
}

// Test function for GPGGA sentence
void test_gga()
{
    NMEAParser parser;
    const std::string nmea_sentence = "$GPGGA,194546.127,5231.525,N,01323.391,E,1,12,1.0,0.0,M,0.0,M,,*6E\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    assert(nmea_data.valid);

    std::cout << "--- GPGGA Test ---" << std::endl;
    assert(nmea_data.gps_data.time.hour == 19);
    assert(nmea_data.gps_data.time.minute == 45);
    assert(nmea_data.gps_data.time.second == 46);
    assert(nmea_data.gps_data.time.centisecond == 12);

    constexpr double latitude_expected = 52.525416666666666;
    constexpr double longitude_expected = 13.38985;
    assert(double_equal(nmea_data.gps_data.latitude, latitude_expected));
    assert(double_equal(nmea_data.gps_data.longitude, longitude_expected));
    assert(double_equal(nmea_data.gps_data.altitude, 0.0)); // Altitude is 0.0 in this sentence
    assert(nmea_data.gps_data.fix == gps_fix_t::GPS_FIX_GPS);
    assert(nmea_data.gps_data.num_use_sat == 12);
    assert(double_equal(nmea_data.gps_data.hdop, 1.0));
    std::cout << "GPGGA test passed." << std::endl << std::endl;
}

// Test function for GPRMC sentence
void test_rmc()
{
    NMEAParser parser;
    const std::string nmea_sentence = "$GPRMC,081836,A,3751.65,S,14507.36,E,000.0,360.0,130998,011.3,E*62\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    assert(nmea_data.valid);

    std::cout << "--- GPRMC Test ---" << std::endl;
    assert(nmea_data.gps_data.time.hour == 8);
    assert(nmea_data.gps_data.time.minute == 18);
    assert(nmea_data.gps_data.time.second == 36);

    assert(nmea_data.gps_data.date.day == 13);
    assert(nmea_data.gps_data.date.month == 9);
    assert(nmea_data.gps_data.date.year == 98); // Year 1998, stored as 98

    constexpr double latitude_expected = -37.860833333333336; // 37 degrees 51.65 minutes South
    constexpr double longitude_expected = 145.12266666666667; // 145 degrees 07.36 minutes East
    assert(double_equal(nmea_data.gps_data.latitude, latitude_expected));
    assert(double_equal(nmea_data.gps_data.longitude, longitude_expected));

    assert(double_equal(nmea_data.gps_data.speed, 0.0)); // Speed in knots is 000.0, convert to m/s
    assert(double_equal(nmea_data.gps_data.course, 360.0));
    assert(float_equal(nmea_data.gps_data.variation, 11.3));
    assert(nmea_data.gps_data.is_valid == true);
    std::cout << "GPRMC test passed." << std::endl << std::endl;
}

// Test function for GPGSA sentence
void test_gsa()
{
    NMEAParser parser;
    const std::string nmea_sentence = "$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    assert(nmea_data.valid);

    std::cout << "--- GPGSA Test ---" << std::endl;
    assert(nmea_data.gps_data.fix_mode == gps_fix_mode_t::GPS_MODE_3D);
    assert(nmea_data.gps_data.use_sat_id[0] == 4);
    assert(nmea_data.gps_data.use_sat_id[1] == 5);
    assert(nmea_data.gps_data.use_sat_id[3] == 9);
    assert(nmea_data.gps_data.use_sat_id[4] == 12);
    assert(nmea_data.gps_data.use_sat_id[7] == 24);
    assert(float_equal(nmea_data.gps_data.pdop, 2.5));
    assert(float_equal(nmea_data.gps_data.hdop, 1.3));
    assert(float_equal(nmea_data.gps_data.vdop, 2.1));
    std::cout << "GPGSA test passed." << std::endl << std::endl;
}

// Test function for GPGSV sentence (single sentence)
void test_gsv_single_sentence()
{
    NMEAParser parser;
    // User's provided sentence
    const std::string nmea_sentence1 = "$GPGSV,3,1,11,20,67,046,45,06,17,147,44,29,27,281,,07,24,051,40*7D\r\n";

    process_nmea_sentence(parser, nmea_sentence1);

    const NMEA_t nmea_data = parser.get_nmea_data();
    assert(nmea_data.valid);

    std::cout << "--- GPGSV Single Sentence Test ---" << std::endl;
    // Total satellites in view (from field 4 of the first GSV sentence)
    assert(nmea_data.gps_data.num_sat_view == 11);
    // Total number of GSV sentences in this cycle (from field 2)
    assert(nmea_data.sat_count == 3);
    // Current GSV sentence number (from field 3)
    assert(nmea_data.sat_num == 1); // After processing sentence1, sat_num should be 1

    // Check satellite 1 based on the provided sentence
    assert(nmea_data.gps_data.view_sat_desc[0].num == 20);
    assert(nmea_data.gps_data.view_sat_desc[0].elevation == 67);
    assert(nmea_data.gps_data.view_sat_desc[0].azimuth == 46);
    assert(nmea_data.gps_data.view_sat_desc[0].snr == 45);

    // Check satellite 2
    assert(nmea_data.gps_data.view_sat_desc[1].num == 6);
    assert(nmea_data.gps_data.view_sat_desc[1].elevation == 17);
    assert(nmea_data.gps_data.view_sat_desc[1].azimuth == 147);
    assert(nmea_data.gps_data.view_sat_desc[1].snr == 44);

    // Check satellite 3 (SNR is empty in the sentence, should be 0)
    assert(nmea_data.gps_data.view_sat_desc[2].num == 29);
    assert(nmea_data.gps_data.view_sat_desc[2].elevation == 27);
    assert(nmea_data.gps_data.view_sat_desc[2].azimuth == 281);
    assert(nmea_data.gps_data.view_sat_desc[2].snr == 0); // Empty SNR usually parsed as 0

    // Check satellite 4
    assert(nmea_data.gps_data.view_sat_desc[3].num == 7);
    assert(nmea_data.gps_data.view_sat_desc[3].elevation == 24);
    assert(nmea_data.gps_data.view_sat_desc[3].azimuth == 51);
    assert(nmea_data.gps_data.view_sat_desc[3].snr == 40);

    std::cout << "GPGSV single sentence test passed." << std::endl << std::endl;
}

// Test function for GPGSV sentence (multiple sentences to fill GPS_MAX_SAT_VIEW)
void test_gsv_multiple_sentences()
{
    NMEAParser parser;
    std::cout << "--- GPGSV Multiple Sentences Test ---" << std::endl;

    // Generate 6 GSV sentences to fill GPS_MAX_SAT_VIEW (24 satellites)
    // Each sentence reports 4 satellites.
    // Total satellites in view will be 24.
    // Total messages will be 6.

    // Sentence 1 of 6
    process_nmea_sentence(parser, "$GPGSV,6,1,24,01,40,083,46,02,17,308,41,03,07,038,35,04,05,209,38*76\r\n");
    // Sentence 2 of 6
    process_nmea_sentence(parser, "$GPGSV,6,2,24,05,55,120,42,06,22,250,39,07,60,010,40,08,30,180,37*72\r\n");
    // Sentence 3 of 6
    process_nmea_sentence(parser, "$GPGSV,6,3,24,09,15,045,36,10,25,315,34,11,48,090,43,12,10,270,32*71\r\n");
    // Sentence 4 of 6
    process_nmea_sentence(parser, "$GPGSV,6,4,24,13,33,150,41,14,08,060,30,15,65,240,45,16,12,030,31*73\r\n");
    // Sentence 5 of 6
    process_nmea_sentence(parser, "$GPGSV,6,5,24,17,20,100,33,18,40,290,40,19,05,170,28,20,50,005,44*78\r\n");
    // Sentence 6 of 6
    process_nmea_sentence(parser, "$GPGSV,6,6,24,21,18,210,36,22,28,330,39,23,45,110,42,24,09,200,30*7B\r\n");


    const NMEA_t nmea_data = parser.get_nmea_data();
    assert(nmea_data.valid);

    assert(nmea_data.gps_data.num_sat_view == 24); // Total satellites in view
    assert(nmea_data.sat_count == 6); // Total number of GSV sentences
    assert(nmea_data.sat_num == 6); // Current GSV sentence number (last processed)

    // Verify a few satellites from different sentences
    // Satellite from first sentence (index 0)
    assert(nmea_data.gps_data.view_sat_desc[0].num == 1);
    assert(nmea_data.gps_data.view_sat_desc[0].snr == 46);

    // Satellite from second sentence (index 4)
    assert(nmea_data.gps_data.view_sat_desc[4].num == 5);
    assert(nmea_data.gps_data.view_sat_desc[4].snr == 42);

    // Satellite from third sentence (index 8)
    assert(nmea_data.gps_data.view_sat_desc[8].num == 9);
    assert(nmea_data.gps_data.view_sat_desc[8].snr == 36);

    // Satellite from last sentence (index 23)
    assert(nmea_data.gps_data.view_sat_desc[23].num == 24);
    assert(nmea_data.gps_data.view_sat_desc[23].snr == 30);

    std::cout << "GPGSV multiple sentences test passed." << std::endl << std::endl;
}


// Test function for GPGLL sentence
void test_gll()
{
    NMEAParser parser;
    const std::string nmea_sentence = "$GPGLL,4916.45,N,12311.12,W,225444,A,*1D\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    assert(nmea_data.valid);

    std::cout << "--- GPGLL Test ---" << std::endl;
    constexpr double latitude_expected = 49.274166666666666; // 49 degrees 16.45 minutes North
    constexpr double longitude_expected = -123.18533333333333; // 123 degrees 11.12 minutes West
    assert(double_equal(nmea_data.gps_data.latitude, latitude_expected));
    assert(double_equal(nmea_data.gps_data.longitude, longitude_expected));

    assert(nmea_data.gps_data.time.hour == 22);
    assert(nmea_data.gps_data.time.minute == 54);
    assert(nmea_data.gps_data.time.second == 44);
    assert(nmea_data.gps_data.is_valid == true);
    std::cout << "GPGLL test passed." << std::endl << std::endl;
}

// Test function for GPVTG sentence
void test_vtg()
{
    NMEAParser parser;
    const std::string nmea_sentence = "$GPVTG,054.7,T,034.4,M,005.5,N,010.2,K,A*25\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    assert(nmea_data.valid);

    std::cout << "--- GPVTG Test ---" << std::endl;
    assert(float_equal(nmea_data.gps_data.course, 54.7)); // True course
    assert(float_equal(nmea_data.gps_data.speed, 5.5 * 1.852f / 3.6f)); // Convert knots to m/s
    std::cout << "GPVTG test passed." << std::endl << std::endl;
}

// Test function for an invalid checksum
void test_invalid_checksum()
{
    NMEAParser parser;
    // Checksum should be 6E, but changed to 6F
    const std::string nmea_sentence = "$GPGGA,194546.127,5231.525,N,01323.391,E,1,12,1.0,0.0,M,0.0,M,,*6F\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    std::cout << "--- Invalid Checksum Test ---" << std::endl;
    assert(!nmea_data.valid); // Should be invalid due to checksum
    std::cout << "Invalid checksum test passed (sentence marked as invalid)." << std::endl << std::endl;
}

// Test function for an incomplete sentence
void test_incomplete_sentence()
{
    NMEAParser parser;
    const std::string nmea_sentence = "$GPGGA,194546.127,5231.525,N,01323.391,E,1,12,1.0,0.0,M,0.0,M,,*6E";
    // Missing \r\n
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    std::cout << "--- Incomplete Sentence Test ---" << std::endl;
    assert(!nmea_data.valid); // Should be invalid because it's not terminated
    std::cout << "Incomplete sentence test passed (sentence marked as invalid)." << std::endl << std::endl;

    // Test with only a start character
    NMEAParser parser2;
    process_nmea_sentence(parser2, "$");
    const NMEA_t nmea_data2 = parser2.get_nmea_data();
    assert(!nmea_data2.valid);
    std::cout << "Partial sentence test passed." << std::endl << std::endl;
}

// Test function for parsing invalid/empty fields
void test_invalid_fields()
{
    NMEAParser parser;
    // Missing latitude, longitude, fix type, etc.
    const std::string nmea_sentence = "$GPGGA,194546.127,,,,,,,,,0.0,M,0.0,M,,*6B\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    std::cout << "--- Invalid Fields Test ---" << std::endl;
    assert(nmea_data.valid); // Checksum is valid, but data fields are empty/invalid
    // The parser should handle empty fields gracefully, likely resulting in default/zero values or invalid flags
    assert(double_equal(nmea_data.gps_data.latitude, 0.0));
    assert(double_equal(nmea_data.gps_data.longitude, 0.0));
    assert(nmea_data.gps_data.fix == gps_fix_t::GPS_FIX_INVALID);
    std::cout << "Invalid fields test passed (handled gracefully)." << std::endl << std::endl;
}

// Test function for conflict sentences
void test_conflict_sentences()
{
    NMEAParser parser;
    // Two conflicting sentences with the same time but different data
    const std::string nmea_sentence = "$GPGGA,194545.810,5231.530,$GPGGA,194546.127,5231.525,N,01323.391,E,1,12,1.0,0.0,M,0.0,M,,*6E\r\n";
    process_nmea_sentence(parser, nmea_sentence);

    const NMEA_t nmea_data = parser.get_nmea_data();
    std::cout << "--- Conflict Sentences Test ---" << std::endl;
    assert(nmea_data.valid); // Checksum is valid
    // The parser should ignore the first part of the sentence and only process the valid GPGGA data
    assert(nmea_data.gps_data.time.hour == 19);
    assert(nmea_data.gps_data.time.minute == 45);
    assert(nmea_data.gps_data.time.second == 46);
    assert(nmea_data.gps_data.time.centisecond == 12);
    constexpr double latitude_expected = 52.525416666666666; // 52 degrees 31.525 minutes North
    constexpr double longitude_expected = 13.38985; // 13 degrees 23.391 minutes East
    assert(double_equal(nmea_data.gps_data.latitude, latitude_expected));
    assert(double_equal(nmea_data.gps_data.longitude, longitude_expected));
    assert(nmea_data.gps_data.fix == gps_fix_t::GPS_FIX_GPS);
    assert(nmea_data.gps_data.num_use_sat == 12);
    assert(double_equal(nmea_data.gps_data.hdop, 1.0));
    std::cout << "Conflict sentences test passed (handled correctly)." << std::endl << std::endl;


}

// New test function for provided NMEA log data
void test_log_data()
{
    NMEAParser parser;
    std::cout << "--- NMEA Log Data Test ---" << std::endl;

    const std::vector<std::string> log_lines = {
        "$GPGGA,083344.518,3515.532,N,13943.325,E,1,12,1.0,0.0,M,0.0,M,,*64\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083344.518,A,3515.532,N,13943.325,E,072.6,073.3,310525,000.0,W*74\r\n",
        "$GPGGA,083345.518,3515.538,N,13943.348,E,1,12,1.0,0.0,M,0.0,M,,*64\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083345.518,A,3515.538,N,13943.348,E,993.9,067.5,310525,000.0,W*7E\r\n",
        "$GPGGA,083346.518,3515.644,N,13943.661,E,1,12,1.0,0.0,M,0.0,M,,*61\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083346.518,A,3515.644,N,13943.661,E,127.1,338.6,310525,000.0,W*7E\r\n",
        "$GPGGA,083347.518,3515.677,N,13943.645,E,1,12,1.0,0.0,M,0.0,M,,*66\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083347.518,A,3515.677,N,13943.645,E,781.7,247.3,310525,000.0,W*79\r\n",
        "$GPGGA,083348.518,3515.593,N,13943.400,E,1,12,1.0,0.0,M,0.0,M,,*63\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083348.518,A,3515.593,N,13943.400,E,408.2,263.1,310525,000.0,W*7F\r\n",
        "$GPGGA,083349.518,3515.579,N,13943.262,E,1,12,1.0,0.0,M,0.0,M,,*64\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083349.518,A,3515.579,N,13943.262,E,107.9,352.4,310525,000.0,W*7F\r\n",
        "$GPGGA,083350.518,3515.609,N,13943.257,E,1,12,1.0,0.0,M,0.0,M,,*6E\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083350.518,A,3515.609,N,13943.257,E,038.8,347.3,310525,000.0,W*7A\r\n",
        "$GPGGA,083351.518,3515.619,N,13943.254,E,1,12,1.0,0.0,M,0.0,M,,*6D\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083351.518,A,3515.619,N,13943.254,E,213.0,262.3,310525,000.0,W*7C\r\n",
        "$GPGGA,083352.518,3515.612,N,13943.182,E,1,12,1.0,0.0,M,0.0,M,,*6D\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083352.518,A,3515.612,N,13943.182,E,836.7,174.1,310525,000.0,W*70\r\n",
        "$GPGGA,083353.518,3515.381,N,13943.212,E,1,12,1.0,0.0,M,0.0,M,,*69\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083353.518,A,3515.381,N,13943.212,E,228.4,084.3,310525,000.0,W*7E\r\n",
        "$GPGGA,083354.518,3515.387,N,13943.289,E,1,12,1.0,0.0,M,0.0,M,,*6A\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083354.518,A,3515.387,N,13943.289,E,529.7,353.6,310525,000.0,W*74\r\n",
        "$GPGGA,083355.518,3515.533,N,13943.269,E,1,12,1.0,0.0,M,0.0,M,,*6C\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083355.518,A,3515.533,N,13943.269,E,126.7,083.8,310525,000.0,W*79\r\n",
        "$GPGGA,083356.518,3515.537,N,13943.312,E,1,12,1.0,0.0,M,0.0,M,,*66\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083356.518,A,3515.537,N,13943.312,E,041.6,112.8,310525,000.0,W*7B\r\n",
        "$GPGGA,083357.518,3515.532,N,13943.325,E,1,12,1.0,0.0,M,0.0,M,,*66\r\n",
        "$GPGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,1.0,1.0,1.0*30\r\n",
        "$GPRMC,083357.518,A,3515.532,N,13943.325,E,041.6,112.8,310525,000.0,W*7B\r\n"
    };

    for (const auto& line : log_lines)
    {
        process_nmea_sentence(parser, line);
    }

    const NMEA_t nmea_data = parser.get_nmea_data();

    // Verify the final state after processing all log data
    // Based on the last RMC sentence: $GPRMC,060710.722,A,3515.583,N,22016.519,W,000.0,000.0,310525,000.0,W*69
    assert(nmea_data.valid);

    // Time: 08:33:57.518
    assert(nmea_data.gps_data.time.hour == 8);
    assert(nmea_data.gps_data.time.minute == 33);
    assert(nmea_data.gps_data.time.second == 57);
    assert(nmea_data.gps_data.time.centisecond == 51);

    // Date: 31/05/2025
    assert(nmea_data.gps_data.date.day == 31);
    assert(nmea_data.gps_data.date.month == 5);
    assert(nmea_data.gps_data.date.year == 25);

    // Latitude: 35 degrees 15.532
    constexpr double expected_latitude = 35 + 15.532 / 60; // North is positive
    assert(double_equal(nmea_data.gps_data.latitude, expected_latitude));

    // Longitude: 139 degrees 43.325
    constexpr double expected_longitude = 139 + 43.325 / 60; // East is positive
    assert(double_equal(nmea_data.gps_data.longitude, expected_longitude));

    // Speed: 041.6 knots converted to m/s
    constexpr float expected_speed_knots = 41.6;
    constexpr float expected_speed_mps = expected_speed_knots * 1.852 / 3.6; // Convert knots to m/s
    assert(float_equal(nmea_data.gps_data.speed, expected_speed_mps));

    // Course: 112.8 degrees
    assert(float_equal(nmea_data.gps_data.course, 112.8));

    // Fix: GPS_FIX_GPS (from GGA)
    assert(nmea_data.gps_data.fix == gps_fix_t::GPS_FIX_GPS);

    // Fix Mode: GPS_MODE_3D (from GSA)
    assert(nmea_data.gps_data.fix_mode == gps_fix_mode_t::GPS_MODE_3D);

    // Number of used satellites: 12 (from GGA and GSA)
    assert(nmea_data.gps_data.num_use_sat == 12);

    // HDOP: 1.0 (from GGA and GSA)
    assert(double_equal(nmea_data.gps_data.hdop, 1.0f));

    std::cout << "NMEA log data test passed." << std::endl << std::endl;
}


// Test main function
int main()
{
    try
    {
        test_gga();
        test_rmc();
        test_gsa();
        test_gsv_single_sentence(); // Renamed for clarity
        test_gsv_multiple_sentences(); // New test
        test_gll();
        test_vtg();
        test_invalid_checksum();
        test_incomplete_sentence();
        test_invalid_fields();
        test_log_data(); // New test
        std::cout << "All tests passed!" << std::endl;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Test failed: " << e.what() << std::endl;
        return 1;
    }
    catch (...)
    {
        std::cerr << "Unknown exception occurred" << std::endl;
        return 1;
    }
    return 0;
}
