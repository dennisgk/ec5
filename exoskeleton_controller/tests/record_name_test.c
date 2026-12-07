#include "record_name.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    uint32_t sequence, id;
    char name[32];
    assert(record_name_format(name, sizeof(name), 1, 0xc021b833));
    assert(!strcmp(name, "0001_c021b833.bin"));
    assert(record_name_parse(name, &sequence, &id) && sequence == 1 && id == 0xc021b833);
    assert(record_name_format(name, sizeof(name), 10000, 0x1234));
    assert(!strcmp(name, "10000_00001234.bin"));
    assert(record_name_parse(name, &sequence, &id) && sequence == 10000 && id == 0x1234);
    assert(record_name_format(name, sizeof(name), UINT32_MAX, UINT32_MAX));
    assert(record_name_parse(name, &sequence, &id) && sequence == UINT32_MAX && id == UINT32_MAX);
    assert(record_name_parse("c021B833.bin", &sequence, &id) && sequence == 0 && id == 0xc021b833);
    assert(!record_name_format(name, 8, 1, 1));
    assert(!record_name_format(name, sizeof(name), 0, 1));
    assert(!record_name_format(name, sizeof(name), 1, 0));
    const char *bad[] = {"",
                         "latest.id",
                         "1.bin",
                         "0000_c021b833.bin",
                         "-1_c021b833.bin",
                         "4294967296_c021b833.bin",
                         "0001_00000000.bin",
                         "0001_c021b83z.bin",
                         "0001_c021b833.bin.bak",
                         "0001__c021b833.bin",
                         "0001_c021b833.bi"};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        assert(!record_name_parse(bad[i], &sequence, &id));
    }
    puts(
        "Recording names: chronological prefixes, legacy IDs, overflow and malformed names passed");
    return 0;
}
