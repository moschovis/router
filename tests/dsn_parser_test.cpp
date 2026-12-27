// Σύντομο test για lexer + parser (χωρίς framework· αργότερα → Catch2/GoogleTest).
#include "dsn/dsn_lexer.hpp"
#include "dsn/dsn_parser.hpp"

#include <algorithm>
#include <cstdio>
#include <string_view>

using namespace pcb;
using namespace pcb::dsn;

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
    } while (0)

// Μικρό DSN στη μορφή που εξάγει το KiCad (um, resolution 10, y προς τα πάνω).
constexpr std::string_view kBoard = R"DSN(
(pcb "C:\boards\demo.dsn"
  (parser
    (string_quote ")
    (space_in_quoted_tokens on)
    (host_cad "KiCad's Pcbnew")
    (host_version "8.0.4")
  )
  (resolution um 10)
  (unit um)
  (structure
    (layer F.Cu (type signal) (property (index 0)))
    (layer B.Cu (type signal) (property (index 1)))
    (boundary (path pcb 0  100000 -60000  150000 -60000  150000 -100000  100000 -100000  100000 -60000))
    (boundary (path signal 0  100500 -60500  149500 -60500  149500 -99500  100500 -99500))
    (keepout "" (polygon F.Cu 0  101000 -61000  102000 -61000  102000 -62000))
    (plane GND (polygon B.Cu 0 100000 -60000 150000 -60000 150000 -100000))
    (via "Via[0-1]_600:300_um")
    (rule
      (width 250)
      (clearance 200.1)
      (clearance 50 (type smd_smd))
    )
  )
  (placement
    (component "Resistor_SMD:R_0603"
      (place R1 120000 -80000 front 0 (PN 10k))
      (place R2 130000 -80000 front 90 (PN 10k))
      (place R3 140000 -80000 back 0 (PN 1k))
    )
    (component Conn_1x02
      (place J1 110000 -90000 front 0 (PN Conn))
    )
  )
  (library
    (image "Resistor_SMD:R_0603"
      (outline (path signal 50  -1480 730  1480 730  1480 -730  -1480 -730))
      (pin Rect[T]Pad_975x950_um 1 -825 0)
      (pin RoundRect[T]Pad_975x950_um 2 825 0)
      (keepout "" (circle F.Cu 100))
    )
    (image Conn_1x02
      (pin Rect[A]Pad_1700x1700_um 1 0 0)
      (pin Round[A]Pad_1700_um (rotate 90) 2 0 -2540)
    )
    (padstack Rect[T]Pad_975x950_um
      (shape (rect F.Cu -487.5 -475 487.5 475))
      (attach off)
    )
    (padstack RoundRect[T]Pad_975x950_um
      (shape (polygon F.Cu 0  -487.5 475  487.5 475  487.5 -475  -487.5 -475))
      (attach off)
    )
    (padstack Rect[A]Pad_1700x1700_um
      (shape (rect F.Cu -850 -850 850 850))
      (shape (rect B.Cu -850 -850 850 850))
      (attach off)
    )
    (padstack Round[A]Pad_1700_um
      (shape (circle F.Cu 1700))
      (shape (circle B.Cu 1700))
      (attach off)
    )
    (padstack "Via[0-1]_600:300_um"
      (shape (circle F.Cu 600))
      (shape (circle B.Cu 600))
      (attach off)
    )
  )
# σχόλιο σε δική του γραμμή
  (network
    (net GND (pins R1-2 R2-2 J1-2))
    (net "Net-(R1-Pad1)" (pins R1-1 R3-1 X9-1))
    (net RST# (pins R2-1))
    (class kicad_default "" GND RST# (circuit (use_via "Via[0-1]_600:300_um")) (rule (width 250)))
  )
  (wiring (wire (path F.Cu 250 0 0 10 10) (net GND)))
)
)DSN";

static void test_lexer() {
    Lexer lx{R"((a "b c" (string_quote ') 'd e' f# ))"};
    const TokenKind k[] = {TokenKind::LParen, TokenKind::Atom, TokenKind::String,
                           TokenKind::LParen, TokenKind::Atom, TokenKind::Atom,
                           TokenKind::RParen, TokenKind::String, TokenKind::Atom,
                           TokenKind::RParen, TokenKind::End};
    const std::string_view t[] = {"(", "a", "b c", "(", "string_quote", "'", ")", "d e", "f#", ")", ""};
    for (std::size_t i = 0; i < std::size(k); ++i) {
        const Token tok = lx.next();
        CHECK(tok.kind == k[i]);
        CHECK(tok.text == t[i]);
    }

    Lexer skip{"(a (b (c d) \"e)\" ) f) tail"};
    (void)skip.next(); (void)skip.next();  // "(" "a"
    skip.skip_rest_of_list();
    CHECK(skip.next().text == "tail");

    bool threw = false;
    try { Lexer bad{"(a (b c)"}; (void)bad.next(); bad.skip_rest_of_list(); }
    catch (const DsnError& e) { threw = true; }
    CHECK(threw);
}

static void test_numbers() {
    CHECK(parse_length("200.1", 1'000) == 200'100);
    CHECK(parse_length("-487.5", 1'000) == -487'500);
    CHECK(parse_length("10", 25'400) == 254'000);           // 10 mil
    CHECK(parse_length("0.0000001", 25'400'000) == 3);       // 2.54 nm → 3
    CHECK(!parse_length("1e3", 1'000) && !parse_length("-", 1'000) && !parse_length("", 1));
}

static void test_board() {
    const ParseResult r = parse_dsn(kBoard);
    const Board& b = r.board;
    for (const auto& w : r.warnings) std::printf("  warning: %s\n", w.c_str());

    CHECK(b.layer_count() == 2);
    CHECK(b.layer(LayerId{0}).name == "F.Cu" && b.layer(LayerId{1}).preferred == Direction::Vertical);
    CHECK(b.outline() == Box::from_corners({mm(100), mm(-100)}, {mm(150), mm(-60)}));

    CHECK(b.rules().track_width == 250'000);
    CHECK(b.rules().clearance == 200'100);   // όχι το (type smd_smd)
    CHECK(b.rules().via_diameter == 600'000);
    CHECK(b.rules().via_drill == 300'000);

    CHECK(b.pad_count() == 8);

    // R1 pin 1: rect, front, χωρίς περιστροφή → ακριβές.
    const Pad& r1 = b.pad(*b.find_pad("R1", "1"));
    CHECK(r1.position == (Point{mm(119.175), mm(-80)}));
    CHECK(std::get<Box>(r1.shape) == Box::from_corners({118'687'500, -80'475'000},
                                                      {119'662'500, -79'525'000}));
    CHECK(r1.on_layer(LayerId{0}) && !r1.is_through_hole());

    // R2 στις 90°: το pin 1 πάει από κάτω και το pad γυρίζει (975 ↔ 950).
    const Pad& r2 = b.pad(*b.find_pad("R2", "1"));
    CHECK(r2.position == (Point{mm(130), mm(-80.825)}));
    CHECK(r2.bbox().width() == 950'000 && r2.bbox().height() == 975'000);

    // R3 στο back: καθρέφτης στο x και SMD pad στο B.Cu.
    const Pad& r3 = b.pad(*b.find_pad("R3", "1"));
    CHECK(r3.position == (Point{mm(140.825), mm(-80)}));
    CHECK(r3.on_layer(LayerId{1}) && !r3.on_layer(LayerId{0}));

    // J1: through-hole, στρογγυλό pad (rotate του pin δεν αλλάζει τον κύκλο).
    const Pad& j2 = b.pad(*b.find_pad("J1", "2"));
    CHECK(j2.is_through_hole());
    CHECK(std::get<Disk>(j2.shape) == (Disk{{mm(110), mm(-92.54)}, 850'000}));

    CHECK(b.net_count() == 3);
    CHECK(b.net(*b.find_net("GND")).pad_count() == 3);
    CHECK(b.net(*b.find_net("Net-(R1-Pad1)")).pad_count() == 2);  // X9-1 δεν υπάρχει
    CHECK(b.net(*b.find_net("RST#")).pad_count() == 1);
    CHECK(!b.pad(*b.find_pad("J1", "1")).net);  // pad χωρίς net

    bool unknown_pin_warned = false;
    for (const auto& w : r.warnings) unknown_pin_warned |= w.find("X9-1") != std::string::npos;
    CHECK(unknown_pin_warned);
}

// Net classes, rotated pads and keepouts, as KiCad writes them.
constexpr std::string_view kClasses = R"DSN(
(pcb x (parser (string_quote ")) (unit um)
  (structure (layer F.Cu) (layer B.Cu)
    (boundary (path pcb 0  0 0  40000 0  40000 -30000  0 -30000  0 0))
    (keepout "" (polygon F.Cu 0  1000 -20000  5000 -20000  5000 -25000  1000 -25000))
    (wire_keepout "" (rect B.Cu 1000 -5000 2000 -4000))
    (keepout "" (polygon F.Cu 0  5000 -5000  35000 -5000  35000 -15000  5000 -15000))
    (via "Via_600:300_um" "Via_900:400_um")
    (rule (width 200) (clearance 150)))
  (placement
    (component Two (place R1 10000 -10000 front 45) (place R2 20000 -10000 front 0) (place R3 30000 -10000 front 0))
    (component Hole (place H1 35000 -25000 back 90)))
  (library
    (image Two (pin P 1 -1000 0) (pin P 2 1000 0))
    (image Hole (keepout "" (circle F.Cu 3200 1000 0)))
    (padstack P (shape (rect F.Cu -600 -200 600 200)))
    (padstack "Via_600:300_um" (shape (circle F.Cu 600)) (shape (circle B.Cu 600)))
    (padstack "Via_900:400_um" (shape (circle F.Cu 900)) (shape (circle B.Cu 900))))
  (network
    (net SIG (pins R1-1 R2-1)) (net VCC (pins R1-2 R3-2)) (net LONE (pins R3-1))
    (class kicad_default SIG (circuit (use_via "Via_600:300_um")) (rule (width 200) (clearance 150)))
    (class Power VCC (circuit (use_via "Via_900:400_um")) (rule (width 800) (clearance 280)))
    (class HV LONE (circuit (use_via "Via_600:300_um")) (rule (width 3000) (clearance 5000)))))
)DSN";

static void test_classes_and_keepouts() {
    const ParseResult r = parse_dsn(kClasses);
    const Board& b = r.board;
    // Widths per net; the rules hold the strictest class that has a net to route.
    CHECK(b.track_width_of(*b.find_net("SIG")) == 200'000 && b.track_width_of(*b.find_net("VCC")) == 800'000);
    CHECK(b.rules().track_width == 800'000 && b.rules().clearance == 280'000);
    CHECK(b.rules().via_diameter == 900'000 && b.rules().via_drill == 400'000 && r.via_padstack == "Via_900:400_um");
    CHECK(r.default_rules.track_width == 200'000 && r.default_rules.clearance == 150'000);

    // A pad at 45 degrees keeps its own outline: 1.2 x 0.4 mm, not the 1.13 mm
    // square around it. Upright pads stay plain boxes.
    const Pad& turned = b.pad(*b.find_pad("R1", "1"));
    CHECK(turned.outline.hull.size() == 4 && turned.outline.radius == 0);
    CHECK(turned.bbox().width() > 1'130'000 && turned.bbox().width() < 1'133'000);
    CHECK(b.pad(*b.find_pad("R2", "1")).outline.empty());

    // The area around the resistors is a placement area, the others are bans.
    CHECK(b.keepouts().size() == 3);
    bool noted = false;
    for (const auto& w : r.warnings) noted |= w.find("1 keepout area(s) contain pads") != std::string::npos;
    CHECK(noted);
    std::size_t holes = 0;
    for (const Keepout& k : b.keepouts()) {
        if (!k.hole) continue;
        ++holes;  // mirrored and turned by 90 degrees, like a pin of the same image
        CHECK(k.polygon.size() == 1 && k.polygon[0] == (Point{mm(35), mm(-26)}) && k.radius == 1'600'000);
        CHECK(k.layers.test(LayerId{1}) && !k.layers.test(LayerId{0}));
    }
    CHECK(holes == 1);
    CHECK(std::ranges::count_if(b.keepouts(), [](const Keepout& k) { return k.tracks && !k.vias; }) == 1);

    // convex_hull: order, inner and collinear points.
    CHECK(convex_hull({{0, 0}, {4, 4}, {4, 0}, {2, 0}, {1, 1}, {0, 4}}) ==
          (std::vector<Point>{{0, 0}, {4, 0}, {4, 4}, {0, 4}}));
}

static void test_errors() {
    bool threw = false;
    try { (void)parse_dsn("(pcb x (resolution um 10) (structure (layer F.Cu)"); }
    catch (const DsnError& e) { threw = true; std::printf("  expected error: %s\n", e.what()); }
    CHECK(threw);

    threw = false;
    try {
        (void)parse_dsn("(pcb x (unit mm)\n (structure (layer F.Cu)\n (boundary (rect pcb 0 0 abc 5))))");
    } catch (const DsnError& e) { threw = true; std::printf("  expected error: %s\n", e.what()); }
    CHECK(threw);
}

int main() {
    test_lexer();
    test_numbers();
    test_board();
    test_classes_and_keepouts();
    test_errors();
    std::puts(failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
