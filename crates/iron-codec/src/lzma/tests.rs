//! Tests for the LZMA, LZMA2 and `.xz` decoders. The vectors were generated
//! with CPython's `lzma` module (liblzma) from the two inputs below.

use super::*;

/// 3000 compressible bytes.
fn sample(n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| (((i * i) / 7 + i / 13) % 23 + 65) as u8)
        .collect()
}

/// Incompressible bytes from xorshift32.
fn noise(n: usize) -> Vec<u8> {
    let mut x = 0x1234_5678u32;
    (0..n)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            (x & 0xFF) as u8
        })
        .collect()
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

const XZ_CRC32: &str = "fd377a585a0000016922de360200210116000000742fe5a3e00bb7043a5d0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637de4407f48ea6784138baf2e050586a721f0385d4b7e8cf0c9037cd445214863d34c7802a0e486610dded8974078f31920fc3a7c0815f2664fe308ac81af6dd9205f99fba9be176d27b1e08cd35498d7fad4d40e378ec1de5090aaacf50bf2bd0d5eea4d419a1183cd1736929bacfa9e051eed987bf8fb3b6b77ddb451ec76a98db64283ecf80179b7a1fe917c51a49ef09036b99152e65bce570efcfe5723535fffe82537656d7d238fde02bc295be8a7b755f04b437b339896a3bb7c1931808b144452ee7d472d95ea438c2d315a24030960caf25e2bc10e10c403d403cb1c567390bea4a7abfae4a02df9541d4a647f9e1bb8968ffb9f5c38e1773b3fae79da84de1436e2277ee989a9e04fad044242d425cb8b70bc72ece99da168318547eda859d59e4f6dac2294bc46b8c161f91b74ca3ef0571216b035351273ce5c3f5f88793d7d7a5f8ea830a1f4c6054131445f46655cbf36f7d0e67552c5dc573c0b7143fc544c37acda0fa8595e54194920320cb07effcec9973274e8ea9c5c4677270198b0e222b56c7d8b0c58035ea3348589e5dc09115c82813a4844325e5f84799e58b8cef155335ccb147ed651cf72e548a025d8049058d80d61f8b9b4854b59818b289cb63553fd49668b43fe0f907a8bd9a700186cb0656d16fb2194989ecebecf14de45e144089bb56c8ccfc031a3ea5bb2ce127db6cb1e5ab8974ca19e54000d04226548c67b42d17eba81ae99ffe15c42a1010706792d9ad68df41ba7b50b38f5802574f57822f8083c4bc2d567275180d82d111fc382e0294e714e6aee3001e46d4a93200af66b0befe57fe7bdc1cd119d140f364561f2b52f15257bbd89e25a382d63766c70d72175de7e889dd332ffe7d130ef0b977f9d9ba14ff4a48009e61669265a88bde5c8693187d164e61338bb144d6a006d4d548b95714ba684222ed19c13ac6a1fb4b521caf591ea50795f9fffd07f124b8d2dec3d1852fa7b69c9429fd0dad27c43509567ada845fc7871a749bc25980c194c35bad49f1d436979509f1afcbc6938002b667de1720a3b936f003cbd30487e1e6222cf7660c5854895b72f1e9965ff47704b987a0b03b60b4a9ff2c3afa8eed58ccbe0f226bcd687c5d3da230c22a7751921fe5374dceeb76cb34fd0bc658b0c19a72b610b315b691b882debab30b22648f3d85b301ebd9d1d6ce7f82d29c2eb81c5144ccfc8bc7da9ec499de76b5b0a5fd081155f0591123e7cd6e3f3f2332583e36601319aaa311ef4239a80aa7d546ce8a730d8c6fe7e7736a6c8a898c10cbdb5143866775573d845985f228d200000000078b9ecc0001d208b8170000b8f17c6d3e300d8b020000000001595a";
const XZ_CRC64: &str = "fd377a585a000004e6d6b4460200210116000000742fe5a3e00bb7043a5d0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637de4407f48ea6784138baf2e050586a721f0385d4b7e8cf0c9037cd445214863d34c7802a0e486610dded8974078f31920fc3a7c0815f2664fe308ac81af6dd9205f99fba9be176d27b1e08cd35498d7fad4d40e378ec1de5090aaacf50bf2bd0d5eea4d419a1183cd1736929bacfa9e051eed987bf8fb3b6b77ddb451ec76a98db64283ecf80179b7a1fe917c51a49ef09036b99152e65bce570efcfe5723535fffe82537656d7d238fde02bc295be8a7b755f04b437b339896a3bb7c1931808b144452ee7d472d95ea438c2d315a24030960caf25e2bc10e10c403d403cb1c567390bea4a7abfae4a02df9541d4a647f9e1bb8968ffb9f5c38e1773b3fae79da84de1436e2277ee989a9e04fad044242d425cb8b70bc72ece99da168318547eda859d59e4f6dac2294bc46b8c161f91b74ca3ef0571216b035351273ce5c3f5f88793d7d7a5f8ea830a1f4c6054131445f46655cbf36f7d0e67552c5dc573c0b7143fc544c37acda0fa8595e54194920320cb07effcec9973274e8ea9c5c4677270198b0e222b56c7d8b0c58035ea3348589e5dc09115c82813a4844325e5f84799e58b8cef155335ccb147ed651cf72e548a025d8049058d80d61f8b9b4854b59818b289cb63553fd49668b43fe0f907a8bd9a700186cb0656d16fb2194989ecebecf14de45e144089bb56c8ccfc031a3ea5bb2ce127db6cb1e5ab8974ca19e54000d04226548c67b42d17eba81ae99ffe15c42a1010706792d9ad68df41ba7b50b38f5802574f57822f8083c4bc2d567275180d82d111fc382e0294e714e6aee3001e46d4a93200af66b0befe57fe7bdc1cd119d140f364561f2b52f15257bbd89e25a382d63766c70d72175de7e889dd332ffe7d130ef0b977f9d9ba14ff4a48009e61669265a88bde5c8693187d164e61338bb144d6a006d4d548b95714ba684222ed19c13ac6a1fb4b521caf591ea50795f9fffd07f124b8d2dec3d1852fa7b69c9429fd0dad27c43509567ada845fc7871a749bc25980c194c35bad49f1d436979509f1afcbc6938002b667de1720a3b936f003cbd30487e1e6222cf7660c5854895b72f1e9965ff47704b987a0b03b60b4a9ff2c3afa8eed58ccbe0f226bcd687c5d3da230c22a7751921fe5374dceeb76cb34fd0bc658b0c19a72b610b315b691b882debab30b22648f3d85b301ebd9d1d6ce7f82d29c2eb81c5144ccfc8bc7da9ec499de76b5b0a5fd081155f0591123e7cd6e3f3f2332583e36601319aaa311ef4239a80aa7d546ce8a730d8c6fe7e7736a6c8a898c10cbdb5143866775573d845985f228d200000000c287906817578be10001d608b8170000aeb3edf6b1c467fb020000000004595a";
const XZ_NONE: &str = "fd377a585a000000ff12d9410200210116000000742fe5a3e00bb7043a5d0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637de4407f48ea6784138baf2e050586a721f0385d4b7e8cf0c9037cd445214863d34c7802a0e486610dded8974078f31920fc3a7c0815f2664fe308ac81af6dd9205f99fba9be176d27b1e08cd35498d7fad4d40e378ec1de5090aaacf50bf2bd0d5eea4d419a1183cd1736929bacfa9e051eed987bf8fb3b6b77ddb451ec76a98db64283ecf80179b7a1fe917c51a49ef09036b99152e65bce570efcfe5723535fffe82537656d7d238fde02bc295be8a7b755f04b437b339896a3bb7c1931808b144452ee7d472d95ea438c2d315a24030960caf25e2bc10e10c403d403cb1c567390bea4a7abfae4a02df9541d4a647f9e1bb8968ffb9f5c38e1773b3fae79da84de1436e2277ee989a9e04fad044242d425cb8b70bc72ece99da168318547eda859d59e4f6dac2294bc46b8c161f91b74ca3ef0571216b035351273ce5c3f5f88793d7d7a5f8ea830a1f4c6054131445f46655cbf36f7d0e67552c5dc573c0b7143fc544c37acda0fa8595e54194920320cb07effcec9973274e8ea9c5c4677270198b0e222b56c7d8b0c58035ea3348589e5dc09115c82813a4844325e5f84799e58b8cef155335ccb147ed651cf72e548a025d8049058d80d61f8b9b4854b59818b289cb63553fd49668b43fe0f907a8bd9a700186cb0656d16fb2194989ecebecf14de45e144089bb56c8ccfc031a3ea5bb2ce127db6cb1e5ab8974ca19e54000d04226548c67b42d17eba81ae99ffe15c42a1010706792d9ad68df41ba7b50b38f5802574f57822f8083c4bc2d567275180d82d111fc382e0294e714e6aee3001e46d4a93200af66b0befe57fe7bdc1cd119d140f364561f2b52f15257bbd89e25a382d63766c70d72175de7e889dd332ffe7d130ef0b977f9d9ba14ff4a48009e61669265a88bde5c8693187d164e61338bb144d6a006d4d548b95714ba684222ed19c13ac6a1fb4b521caf591ea50795f9fffd07f124b8d2dec3d1852fa7b69c9429fd0dad27c43509567ada845fc7871a749bc25980c194c35bad49f1d436979509f1afcbc6938002b667de1720a3b936f003cbd30487e1e6222cf7660c5854895b72f1e9965ff47704b987a0b03b60b4a9ff2c3afa8eed58ccbe0f226bcd687c5d3da230c22a7751921fe5374dceeb76cb34fd0bc658b0c19a72b610b315b691b882debab30b22648f3d85b301ebd9d1d6ce7f82d29c2eb81c5144ccfc8bc7da9ec499de76b5b0a5fd081155f0591123e7cd6e3f3f2332583e36601319aaa311ef4239a80aa7d546ce8a730d8c6fe7e7736a6c8a898c10cbdb5143866775573d845985f228d2000000000001ce08b817000058336819a8000afc020000000000595a";
const XZ_SHA256: &str = "fd377a585a00000ae1fb0ca10200210116000000742fe5a3e000c700925d0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637d41ff400000000cb9f81ce1460e4041533f0df4721afe4a1cd51b32babd060d7168bd0538c61140001c601c80100001aacbf8bb6e9df1c02000000000a595a";
const XZ_RANDOM: &str = "fd377a585a000004e6d6b4460200210116000000742fe5a301012ba5a3c498884d1d29a711f8f8a015c669929dc994bf3e0c21d65168f9847bfaac4759ac07ac9a620eeed2290df514be195dc0a500cdef04080eca5fecb879988717b9fc651373d3632482825cc4090a3dcc2d5cc31779407a0eef2d7036dd66baad18f208a507821560472b3e0857791bffb7aaa5aa5949b5eae1ac63abe1d51e41774ebf781413c236f998ae28c0f523767f175d1caeabc3be6e0d45d803e756fa2b58627cbbf13129c44c3eba934c40d41158b6be734c552d6f636b1385e88ef1ade8ac65f9d9109cd2f79c26c3a70ee459bb4662497802fdaca02ebee536addc0e4216ce6d0767617beab7f666b721527a6fba6419e8e0133fc12b1464d3e9e4b073e8aa568b70018f4ff9601665f968baec547999a1e5c4715073df3cecde9ee7a9312346817f2b9764540098d963dabcda82b00001c402ac020000cca9d537b1c467fb020000000004595a";
const XZ_EMPTY: &str = "fd377a585a000004e6d6b446000000001cdf44211fb6f37d010000000004595a";
const XZ_TWO_STREAMS: &str = "fd377a585a0000016922de360200210116000000742fe5a3e001f3013c5d0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637de4407f48ea6784138baf2e050586a721f0385d4b7e8cf0c9037cd445214863d34c7802a0e486610dded8974078f31920fc3a7c0815f2664fe308ac81af6dd9205f99fba9be176d27b1e08cd35498d7fad4d40e378ec1de5090aaacf50bf2bd0d5eea4d419a1183cd1736929bacfa9e051eed987bf8fb3b6b77ddb451ec76a98db64283ecf80179b7a1fe917c51a49ef09036b99152e65bce570efcfe5723535fffe82537656d7d238fdd3952440000e8c0e9b0001d402f40300002de6783b3e300d8b020000000001595afd377a585a000004e6d6b4460200210116000000742fe5a3010063a5a3c498884d1d29a711f8f8a015c669929dc994bf3e0c21d65168f9847bfaac4759ac07ac9a620eeed2290df514be195dc0a500cdef04080eca5fecb879988717b9fc651373d3632482825cc4090a3dcc2d5cc31779407a0eef2d7036dd66baad18f20800931bc175eca5c20600017c649026d3e91fb6f37d010000000004595a";
const XZ_TWO_BLOCKS: &str = "fd377a585a0000016922de360200210116000000742fe5a3e002bb01ad5d0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637de4407f48ea6784138baf2e050586a721f0385d4b7e8cf0c9037cd445214863d34c7802a0e486610dded8974078f31920fc3a7c0815f2664fe308ac81af6dd9205f99fba9be176d27b1e08cd35498d7fad4d40e378ec1de5090aaacf50bf2bd0d5eea4d419a1183cd1736929bacfa9e051eed987bf8fb3b6b77ddb451ec76a98db64283ecf80179b7a1fe917c51a49ef09036b99152e65bce570efcfe5723535fffe82537656d7d238fde02bc295be8a7b755f04b437b339896a3bb7c1931808b144452ee7d472d95ea438c2d315a24030960caf25e2bc10e10c403d403cb1c567390bea4a7abfae4a02df9541d4a647f9e1bb8968ffb9f5c38e1773b3fae79da84de1436e2277ee989a9e04fad044242d425cb8b70bc72ece99d9e99b3198000000004eb695cc0200210116000000742fe5a3010077a5a3c498884d1d29a711f8f8a015c669929dc994bf3e0c21d65168f9847bfaac4759ac07ac9a620eeed2290df514be195dc0a500cdef04080eca5fecb879988717b9fc651373d3632482825cc4090a3dcc2d5cc31779407a0eef2d7036dd66baad18f208a507821560472b3e0857791bffb7aaa5aa5949b5002870fb5a0002c503bc058c0178000000a11f5aad9be35140030000000001595a";
const ALONE: &str = "5d00008000ffffffffffffffff0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637de4407f48ea6784138baf2e050586a721f0385d4b7e8cf0c9037cd445214863d34c7802a0e486610dded8974078f31920fc3a7c0815f2664fe308ac81af6dd9205f99fba9be176d27b1e08cd35498d7fad4d40e378ec1de5090aaacf50bf2bd0d5eea4d419a1183cd1736929bacfa9e051eed987bf8fb3b6b77ddb451ec76a98db64283ecf80179b7a1fe917c51a49ef09036b99152e65bce570efcfe5723535fffe82537656d7d238fde02bc295be8a7b755f04b437b339896a3bb7c1931808b144452ee7d472d95ea438c2d315a24030960caf25e2bc10e10c403d403cb1c567390bea4a7abfae4a02df9541d4a647f9e1bb8968ffb9f5c38e1773b3fae79da84de1436e2277ee989a9e04fad044242d425cb8b70bc72ece99da168318547eda859d59e4f6dac2294bc46b8c161f91b74ca3ef0571216b035351273ce5c3f5f88793d7d7a5f8ea830a1f4c6054131445f46655cbf36f7d0e67552c5dc573c0b7143fc544c37acda0fa8595e54194920320cb07effcec9973274e8ea9c5c4677270198b0e222b56c7d8b0c58035ea3348589e5dc09115c82813a4844325e5f84799e58b8cef155335ccb147ed651cf72e548a025d8049058d80d61f8b9b4854b59818b289cb63553fd49668b43fe0f907a8bd9a700186cb0656d16fb2194989ecebecf14de45e144089bb56c8ccfc031a3ea5bb2ce127db6cb1e5ab8974ca19e54000d04226548c67b42d17eba81ae99ffe15c42a1010706792d9ad68df41ba7b50b38f5802574f57822f8083c4bc2d567275180d82d111fc382e0294e714e6aee3001e46d4a93200af66b0befe57fe7bdc1cd119d140f364561f2b52f15257bbd89e25a382d63766c70d72175de7e889dd332ffe7d130ef0b977f9d9ba14ff4a48009e61669265a88bde5c8693187d164e61338bb144d6a006d4d548b95714ba684222ed19c13ac6a1fb4b521caf591ea50795f9fffd07f124b8d2dec3d1852fa7b69c9429fd0dad27c43509567ada845fc7871a749bc25980c194c35bad49f1d436979509f1afcbc6938002b667de1720a3b936f003cbd30487e1e6222cf7660c5854895b72f1e9965ff47704b987a0b03b60b4a9ff2c3afa8eed58ccbe0f226bcd687c5d3da230c22a7751921fe5374dceeb76cb34fd0bc658b0c19a72b610b315b691b882debab30b22648f3d85b301ebd9d1d6ce7f82d29c2eb81c5144ccfc8bc7da9ec499de76b5b0a5fd081155f0591123e7cd6e3f3f2332583e36601319aaa311ef4239a80aa7d546ce8a730d8c6fe7e7736a6c8a898c10cbdb5143866775573d845985f4fd03a6bcfe73d764";
const ALONE_SMALL: &str = "5d00008000ffffffffffffffff0030c1fbffffffe0000000";
const LZMA2_RAW: &str = "e00bb7043a5d0020e80c88652c0eadc43a7cfbc849d181e310f2dec406a2c6588a754c1c029c179a9550ca05ef10d5c69e888b4d3b8bd24599eb63dad5c24319e47927c374d426510e09a5c04c757ee563f0c3cf54f4e524bbaad50a05381bbb3ad01caea06a0095658832a26c485028a0e8d42ad0ad9f8283a4b5351eddb7bc77d88794a28d39170281a0d486c92acce5e9f53637de4407f48ea6784138baf2e050586a721f0385d4b7e8cf0c9037cd445214863d34c7802a0e486610dded8974078f31920fc3a7c0815f2664fe308ac81af6dd9205f99fba9be176d27b1e08cd35498d7fad4d40e378ec1de5090aaacf50bf2bd0d5eea4d419a1183cd1736929bacfa9e051eed987bf8fb3b6b77ddb451ec76a98db64283ecf80179b7a1fe917c51a49ef09036b99152e65bce570efcfe5723535fffe82537656d7d238fde02bc295be8a7b755f04b437b339896a3bb7c1931808b144452ee7d472d95ea438c2d315a24030960caf25e2bc10e10c403d403cb1c567390bea4a7abfae4a02df9541d4a647f9e1bb8968ffb9f5c38e1773b3fae79da84de1436e2277ee989a9e04fad044242d425cb8b70bc72ece99da168318547eda859d59e4f6dac2294bc46b8c161f91b74ca3ef0571216b035351273ce5c3f5f88793d7d7a5f8ea830a1f4c6054131445f46655cbf36f7d0e67552c5dc573c0b7143fc544c37acda0fa8595e54194920320cb07effcec9973274e8ea9c5c4677270198b0e222b56c7d8b0c58035ea3348589e5dc09115c82813a4844325e5f84799e58b8cef155335ccb147ed651cf72e548a025d8049058d80d61f8b9b4854b59818b289cb63553fd49668b43fe0f907a8bd9a700186cb0656d16fb2194989ecebecf14de45e144089bb56c8ccfc031a3ea5bb2ce127db6cb1e5ab8974ca19e54000d04226548c67b42d17eba81ae99ffe15c42a1010706792d9ad68df41ba7b50b38f5802574f57822f8083c4bc2d567275180d82d111fc382e0294e714e6aee3001e46d4a93200af66b0befe57fe7bdc1cd119d140f364561f2b52f15257bbd89e25a382d63766c70d72175de7e889dd332ffe7d130ef0b977f9d9ba14ff4a48009e61669265a88bde5c8693187d164e61338bb144d6a006d4d548b95714ba684222ed19c13ac6a1fb4b521caf591ea50795f9fffd07f124b8d2dec3d1852fa7b69c9429fd0dad27c43509567ada845fc7871a749bc25980c194c35bad49f1d436979509f1afcbc6938002b667de1720a3b936f003cbd30487e1e6222cf7660c5854895b72f1e9965ff47704b987a0b03b60b4a9ff2c3afa8eed58ccbe0f226bcd687c5d3da230c22a7751921fe5374dceeb76cb34fd0bc658b0c19a72b610b315b691b882debab30b22648f3d85b301ebd9d1d6ce7f82d29c2eb81c5144ccfc8bc7da9ec499de76b5b0a5fd081155f0591123e7cd6e3f3f2332583e36601319aaa311ef4239a80aa7d546ce8a730d8c6fe7e7736a6c8a898c10cbdb5143866775573d845985f228d20000";
const LZMA2_RAW_PROPS: &str = "e0031f0233490020e80c88644242a058617cd822bbecfc75b44eafc870ea9cb72832eac4abf6d0bdaabfbaadb0bc36d56c17383408b0d49ace336020577fe12e4bb13acb54366ac062248dae7d366e567a3086a3ea99dc79e80b66a059f18bb1490531083a38c5710852d55491faf63fbd3f6f529e22d03e0b9880bdaef5de7439514328874c11b4b2b16a104ddc49e39999fda358506ec56d7b234bd53929d025128e20037f6f1d2fc1ce4673f40d6e9f6bee18a3590aa6198a9fd2cf69f17fa8035197ff2d83bafc72349ae1fa977e2ed961ae7aa5dfa794859f3835ba4ae6dc180e6483b57811435fc9b2c097b9bc71badc851340c28d1f73d4e9b3a953524d1d67efdc1ef8e5f1c77416d9bc9174e518501dc10b6961a88919505523b1041c13a67da6cefe41fc8ca11c30229776a8f979c4c311c0c095ffec3d040963e7f1e26872bcec61baf48aefecfb978cf43df4abbb769cd713e4384d6344ea2b0fc417a8c34c1f9086f29ec92651f7979be9aa5dc349d5b48b3aad660eb65718feb7a16fee0c7e4b893632e5bcaa55a14c9562c73301db8d011346d688a41a4c90438ba6c9b03e7777c6cae437211bcfe206c14776b38ff38d3f8895de8f19fe47113ae8954fc930387386e7fbc2c3b4dc547558944113e6c2f866b22ad93e179fa1f520a1d7c228fc489b7375d203c98fcb09f20af869aed0c8641025fc70dc4859a42955b351fb9a54033b5d30caebdcb24c73f779455448b1134f4bdc47b347dbc4f8e6d4bcdc7bcd463f024014246b0fe9846e407751b458aa00";
const LZMA2_RAW_RANDOM: &str = "01012ba5a3c498884d1d29a711f8f8a015c669929dc994bf3e0c21d65168f9847bfaac4759ac07ac9a620eeed2290df514be195dc0a500cdef04080eca5fecb879988717b9fc651373d3632482825cc4090a3dcc2d5cc31779407a0eef2d7036dd66baad18f208a507821560472b3e0857791bffb7aaa5aa5949b5eae1ac63abe1d51e41774ebf781413c236f998ae28c0f523767f175d1caeabc3be6e0d45d803e756fa2b58627cbbf13129c44c3eba934c40d41158b6be734c552d6f636b1385e88ef1ade8ac65f9d9109cd2f79c26c3a70ee459bb4662497802fdaca02ebee536addc0e4216ce6d0767617beab7f666b721527a6fba6419e8e0133fc12b1464d3e9e4b073e8aa568b70018f4ff9601665f968baec547999a1e5c4715073df3cecde9ee7a9312346817f2b97645400";
const XZ_DELTA: &str = "fd377a585a0000016922de3602010301002101104c85a707e0012b00ba5d00207ffc00242117cd5032490ea80cd668fc4d0e97a424423aa3926ceb57467aa96b7da2634dc5d3f6611a4f1e7d32329d1c7cd9f29e33fd54f69dae81719e4279ed8a80a988429b1d38c19a455fe2fcf8cb81cca98f8e4392eb21029b38f93bf22c78a0bfc4279a29d8eb9a18be7c8d777daa46d5216db1b084ea76cb5d3454456e70079df7a5c258e943354f58d1a0b69d337ee0f69d31aae913b553dd2b0d2667180a10197debd30c2eadbec2de20644f50ffdd9575ff7bb7440000006fb19efe0001d201ac0200009a32faa53e300d8b020000000001595a";

const BIG: usize = 1 << 20;

fn expected_mixed(a: usize, b: usize) -> Vec<u8> {
    let mut v = sample(a);
    v.extend_from_slice(&noise(b));
    v
}

#[test]
fn crc64_matches_the_check_value() {
    assert_eq!(crc64(b"123456789"), 0x995D_C9BB_DF19_39FA);
    assert_eq!(crc64(b""), 0);
}

#[test]
fn xz_with_each_supported_check() {
    for v in [XZ_CRC32, XZ_CRC64, XZ_NONE] {
        assert_eq!(xz_decompress(&hex(v), BIG).unwrap(), sample(3000));
    }
}

#[test]
fn xz_incompressible_and_empty() {
    assert_eq!(xz_decompress(&hex(XZ_RANDOM), BIG).unwrap(), noise(300));
    assert_eq!(
        xz_decompress(&hex(XZ_EMPTY), BIG).unwrap(),
        Vec::<u8>::new()
    );
}

#[test]
fn xz_concatenated_streams_and_multiple_blocks() {
    assert_eq!(
        xz_decompress(&hex(XZ_TWO_STREAMS), BIG).unwrap(),
        expected_mixed(500, 100)
    );
    assert_eq!(
        xz_decompress(&hex(XZ_TWO_BLOCKS), BIG).unwrap(),
        expected_mixed(700, 120)
    );
    // Stream padding between and after streams is allowed in fours.
    let mut padded = hex(XZ_CRC32);
    padded.extend_from_slice(&[0; 8]);
    padded.extend_from_slice(&hex(XZ_CRC64));
    padded.extend_from_slice(&[0; 4]);
    let mut want = sample(3000);
    want.extend_from_slice(&sample(3000));
    assert_eq!(xz_decompress(&padded, BIG).unwrap(), want);
    padded.push(0);
    assert!(xz_decompress(&padded, BIG).is_err());
}

#[test]
fn xz_refuses_what_it_cannot_decode() {
    let e = xz_decompress(&hex(XZ_SHA256), BIG).unwrap_err();
    assert!(e.to_string().contains("SHA-256"), "{e}");
    let e = xz_decompress(&hex(XZ_DELTA), BIG).unwrap_err();
    assert!(matches!(e, LzmaError::Unsupported(_)), "{e}");
    assert!(xz_decompress(&[], BIG).is_err());
    assert!(xz_decompress(b"not xz at all, not at all", BIG).is_err());
}

#[test]
fn xz_never_returns_wrong_data_after_a_flip() {
    let good = hex(XZ_CRC64);
    for i in 0..good.len() {
        let mut bad = good.clone();
        bad[i] ^= 0x01;
        if let Ok(out) = xz_decompress(&bad, BIG) {
            assert_eq!(out, sample(3000), "flip at {i} gave wrong data");
        }
    }
}

#[test]
fn xz_enforces_the_limit() {
    for v in [XZ_CRC32, XZ_CRC64, XZ_NONE] {
        let data = hex(v);
        assert!(xz_decompress(&data, 3000).is_ok());
        assert_eq!(
            xz_decompress(&data, 2999).unwrap_err(),
            LzmaError::OutputLimitExceeded { limit: 2999 }
        );
    }
    assert_eq!(
        xz_decompress(&hex(XZ_RANDOM), 299).unwrap_err(),
        LzmaError::OutputLimitExceeded { limit: 299 }
    );
    assert!(xz_decompress(&hex(XZ_CRC32), 0).is_err());
}

#[test]
fn legacy_lzma_with_end_marker() {
    assert_eq!(lzma_decompress(&hex(ALONE), BIG).unwrap(), sample(3000));
    assert_eq!(lzma_decompress(&hex(ALONE_SMALL), BIG).unwrap(), b"a");
}

#[test]
fn legacy_lzma_with_known_size() {
    let mut data = hex(ALONE);
    data[5..13].copy_from_slice(&3000u64.to_le_bytes());
    assert_eq!(lzma_decompress(&data, BIG).unwrap(), sample(3000));
    // A size that ends the data early is fine (the rest is ignored); a size
    // beyond what the data holds is not.
    data[5..13].copy_from_slice(&100u64.to_le_bytes());
    assert_eq!(lzma_decompress(&data, BIG).unwrap(), sample(100));
    data[5..13].copy_from_slice(&3001u64.to_le_bytes());
    assert!(lzma_decompress(&data, BIG).is_err());
}

#[test]
fn legacy_lzma_limit_and_headers() {
    let data = hex(ALONE);
    assert_eq!(
        lzma_decompress(&data, 2999).unwrap_err(),
        LzmaError::OutputLimitExceeded { limit: 2999 }
    );
    let mut known = data.clone();
    known[5..13].copy_from_slice(&(u64::MAX - 1).to_le_bytes());
    assert_eq!(
        lzma_decompress(&known, BIG).unwrap_err(),
        LzmaError::OutputLimitExceeded { limit: BIG }
    );
    let mut bad_props = data.clone();
    bad_props[0] = 225;
    assert!(lzma_decompress(&bad_props, BIG).is_err());
    assert!(lzma_decompress(&data[..12], BIG).is_err());
    // A huge claimed dictionary does not allocate: nothing is reserved for it.
    let mut huge = data;
    huge[1..5].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(lzma_decompress(&huge, BIG).unwrap(), sample(3000));
}

#[test]
fn raw_lzma2() {
    assert_eq!(
        lzma2_decompress(&hex(LZMA2_RAW), 1 << 16, BIG).unwrap(),
        sample(3000)
    );
    assert_eq!(
        lzma2_decompress(&hex(LZMA2_RAW_PROPS), 1 << 16, BIG).unwrap(),
        sample(800)
    );
    assert_eq!(
        lzma2_decompress(&hex(LZMA2_RAW_RANDOM), 1 << 16, BIG).unwrap(),
        noise(300)
    );
    assert_eq!(
        lzma2_decompress(&hex(LZMA2_RAW), 1 << 16, 2999).unwrap_err(),
        LzmaError::OutputLimitExceeded { limit: 2999 }
    );
}

#[test]
fn lzma2_dictionary_size_bounds_matches() {
    // With a tiny dictionary a far match is refused or the data still decodes;
    // either way, no panic and no wrong data.
    match lzma2_decompress(&hex(LZMA2_RAW), 0, BIG) {
        Ok(v) => assert_eq!(v, sample(3000)),
        Err(e) => assert!(matches!(e, LzmaError::Corrupt(_)), "{e}"),
    }
}

#[test]
fn lzma2_uncompressed_chunks_and_rules() {
    // Reset-dictionary uncompressed chunk, then a no-reset one, then end.
    let data = [1, 0, 2, b'a', b'b', b'c', 2, 0, 1, b'd', b'e', 0];
    assert_eq!(lzma2_decompress(&data, 4096, 100).unwrap(), b"abcde");
    assert_eq!(
        lzma2_decompress(&data, 4096, 4).unwrap_err(),
        LzmaError::OutputLimitExceeded { limit: 4 }
    );
    // Must start with a dictionary reset.
    assert!(lzma2_decompress(&[2, 0, 0, b'a', 0], 4096, 100).is_err());
    // Control bytes 3..=0x7F are invalid.
    assert!(lzma2_decompress(&[1, 0, 0, b'a', 3, 0], 4096, 100).is_err());
    // An LZMA chunk without properties after an uncompressed reset.
    assert!(
        lzma2_decompress(
            &[1, 0, 0, b'a', 0x80, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0],
            4096,
            100
        )
        .is_err()
    );
    // Truncated.
    assert_eq!(
        lzma2_decompress(&[1, 0, 5, b'a'], 4096, 100).unwrap_err(),
        LzmaError::UnexpectedEof
    );
    assert!(lzma2_decompress(&[], 4096, 100).is_err());
}

#[test]
fn truncation_never_panics() {
    for v in [XZ_CRC64, XZ_TWO_BLOCKS] {
        let xz = hex(v);
        for n in 0..xz.len() {
            assert!(xz_decompress(&xz[..n], BIG).is_err(), "xz prefix {n}");
        }
    }
    let alone = hex(ALONE);
    for n in 0..alone.len() {
        let _ = lzma_decompress(&alone[..n], BIG);
    }
    let raw = hex(LZMA2_RAW);
    for n in 0..raw.len() {
        let _ = lzma2_decompress(&raw[..n], 1 << 16, BIG);
    }
}

#[test]
fn byte_flips_never_panic() {
    for v in [XZ_CRC64, XZ_NONE, XZ_RANDOM, XZ_TWO_BLOCKS] {
        let good = hex(v);
        for i in 0..good.len() {
            for mask in [0x01u8, 0x80, 0xFF] {
                let mut bad = good.clone();
                bad[i] ^= mask;
                let _ = xz_decompress(&bad, 1 << 16);
            }
        }
    }
    for v in [ALONE, ALONE_SMALL] {
        let good = hex(v);
        for i in 0..good.len() {
            for mask in [0x01u8, 0x80, 0xFF] {
                let mut bad = good.clone();
                bad[i] ^= mask;
                let _ = lzma_decompress(&bad, 1 << 16);
            }
        }
    }
    for v in [LZMA2_RAW, LZMA2_RAW_PROPS, LZMA2_RAW_RANDOM] {
        let good = hex(v);
        for i in 0..good.len() {
            for mask in [0x01u8, 0x80, 0xFF] {
                let mut bad = good.clone();
                bad[i] ^= mask;
                let _ = lzma2_decompress(&bad, 1 << 16, 1 << 16);
            }
        }
    }
}
