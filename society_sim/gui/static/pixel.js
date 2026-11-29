"use strict";
// Procedural pixel-art portraits (32x32), drawn from a citizen's data: age, sex, job, worldview group,
// mood, where they are (scene), season, party and a few personal touches. No image files needed.

const PX = (() => {
  function rng(seed) {
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6d2b79f5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  const pickR = (r, xs) => xs[Math.floor(r() * xs.length)];
  const SKIN = ["#f6d7c3", "#eec5a6", "#e0ad87", "#c98d65", "#a96e4a", "#8a5537", "#6a3f28"];
  const HAIR = ["#2b2420", "#4a3226", "#6e4a2f", "#8e4426", "#d6b26a", "#b9772f", "#1d1d24"];
  const darker = (hex, f = 0.75) => {
    const n = parseInt(hex.slice(1), 16);
    const c = [(n >> 16) & 255, (n >> 8) & 255, n & 255].map((v) => Math.max(0, Math.round(v * f)));
    return "#" + c.map((v) => v.toString(16).padStart(2, "0")).join("");
  };

  function draw(canvas, c) {
    const S = 32;
    canvas.width = S; canvas.height = S;
    const g = canvas.getContext("2d");
    g.imageSmoothingEnabled = false;
    const p = (x, y, col) => { if (x >= 0 && y >= 0 && x < S && y < S) { g.fillStyle = col; g.fillRect(x, y, 1, 1); } };
    const rect = (x, y, w, h, col) => { g.fillStyle = col; g.fillRect(x, y, w, h); };
    const r = rng(c.id * 7919 + 17);
    const month = c.month || 0;
    const season = ["winter", "winter", "spring", "spring", "spring", "summer", "summer", "summer", "autumn", "autumn", "autumn", "winter"][month % 12];

    scene(c.scene || "home", season, r, p, rect);

    // ---------------------------------------------------------------- figure
    const skin = SKIN[Math.floor(r() * SKIN.length)];
    const shade = darker(skin, 0.86);
    let hair = HAIR[Math.floor(r() * HAIR.length)];
    if (c.age > 72) hair = "#e4e4e4";
    else if (c.age > 52 && r() < (c.age - 50) / 25) hair = "#a3a3a3";
    const female = c.sex === "female";
    const outfit = clothes(c, r);

    // shoulders & torso
    rect(5, 25, 22, 7, outfit.main);
    rect(4, 27, 1, 5, outfit.main); rect(27, 27, 1, 5, outfit.main);
    rect(6, 24, 20, 1, outfit.main);
    for (let x = 5; x < 27; x++) p(x, 31, darker(outfit.main, 0.8));
    // neck
    rect(13, 21, 6, 4, shade);
    // collar / details
    outfit.details(p, rect);
    if (season === "winter" && !["home", "kitchen", "office", "hospital", "school", "shop", "cafe", "church", "bus"].includes(c.scene)) {
      rect(10, 23, 12, 2, "#b5323a"); p(11, 25, "#b5323a"); p(12, 26, "#b5323a"); // scarf
    }
    // party pin
    if (c.party_color) { p(22, 27, c.party_color); p(23, 27, c.party_color); p(22, 28, c.party_color); p(23, 28, c.party_color); }

    // head
    rect(11, 8, 10, 1, skin);
    rect(10, 9, 12, 12, skin);
    rect(11, 21, 10, 1, skin);
    rect(9, 13, 1, 4, skin); rect(22, 13, 1, 4, skin); // ears
    p(9, 15, shade); p(22, 15, shade);
    for (let y = 9; y < 22; y++) p(21, y, shade); // jaw shadow

    // hair
    const style = female ? pickR(r, ["long", "bob", "bun", "long"]) : (c.age > 55 && r() < 0.45 ? "bald" : pickR(r, ["short", "short", "curly", "side"]));
    drawHair(style, hair, p, rect, r);
    if (!female && c.age > 25 && r() < 0.3) { rect(11, 19, 10, 3, hair); rect(13, 18, 6, 1, hair); rect(14, 19, 4, 1, skin); } // beard

    // face
    const mood = c.mood || "content";
    const eye = "#1f1f24";
    const browY = 11;
    if (mood === "angry") { p(12, browY, hair); p(13, browY + 1, hair); p(14, browY + 1, hair); p(19, browY, hair); p(18, browY + 1, hair); p(17, browY + 1, hair); }
    else if (mood === "sad" || mood === "worried") { p(12, browY + 1, hair); p(13, browY, hair); p(14, browY, hair); p(19, browY + 1, hair); p(18, browY, hair); p(17, browY, hair); }
    else { rect(12, browY, 3, 1, hair); rect(17, browY, 3, 1, hair); }
    if (mood === "tired") { rect(13, 14, 2, 1, eye); rect(17, 14, 2, 1, eye); p(13, 15, shade); p(14, 15, shade); p(17, 15, shade); p(18, 15, shade); }
    else { rect(13, 13, 2, 2, "#ffffff"); rect(17, 13, 2, 2, "#ffffff"); p(14, 14, eye); p(18, 14, eye); p(14, 13, eye); p(18, 13, eye); }
    // nose
    p(16, 16, shade); p(15, 17, shade);
    // mouth
    const lip = "#9c4a4a";
    if (mood === "happy") { p(13, 18, lip); rect(14, 19, 4, 1, lip); p(18, 18, lip); rect(14, 18, 4, 1, "#ffffff"); }
    else if (mood === "content") { p(13, 18, lip); rect(14, 19, 4, 1, lip); p(18, 18, lip); }
    else if (mood === "angry") { rect(14, 18, 4, 2, "#5a1f1f"); rect(14, 18, 4, 1, "#ffffff"); p(11, 16, "#e07a7a"); p(20, 16, "#e07a7a"); }
    else if (mood === "sad") { rect(14, 18, 4, 1, lip); p(13, 19, lip); p(18, 19, lip); p(13, 15, "#7fc4ff"); p(13, 16, "#7fc4ff"); }
    else if (mood === "worried") { p(13, 19, lip); rect(14, 18, 4, 1, lip); p(18, 19, lip); }
    else rect(14, 19, 4, 1, lip);
    if (c.age > 60) { p(11, 17, shade); p(20, 17, shade); p(12, 12, shade); p(19, 12, shade); }
    if (female && r() < 0.5) { p(9, 17, "#ffd166"); p(22, 17, "#ffd166"); } // earrings
    // glasses
    if (c.age > 55 || (c.archetype === "urban_professional" && r() < 0.5) || (c.archetype === "entrepreneur" && r() < 0.3)) {
      const fr = "#2a2a2a";
      rect(12, 12, 4, 1, fr); rect(16, 12, 4, 1, fr); rect(12, 15, 4, 1, fr); rect(16, 15, 4, 1, fr);
      p(12, 13, fr); p(12, 14, fr); p(15, 13, fr); p(15, 14, fr); p(16, 13, fr); p(16, 14, fr); p(19, 13, fr); p(19, 14, fr);
    }
    // headgear
    if (c.archetype === "industrial_worker" && c.sector === "manufacturing") { rect(10, 3, 12, 2, "#f2c230"); rect(9, 5, 14, 3, "#f2c230"); rect(8, 8, 16, 1, "#d9a91f"); rect(15, 2, 2, 1, "#f2c230"); }
    else if (c.archetype === "rural_traditionalist" && r() < 0.7) { rect(10, 3, 12, 5, "#3b5a2e"); rect(9, 8, 15, 1, "#2e4724"); }
    else if (c.archetype === "entrepreneur" && c.age < 45) { rect(9, 12, 1, 4, "#30343b"); rect(22, 12, 1, 4, "#30343b"); rect(10, 6, 12, 1, "#30343b"); }
    if ((c.trends || []).includes("new_platform") && r() < 0.6) { rect(25, 26, 3, 5, "#222"); p(26, 27, "#4cc9f0"); } // phone in hand
  }

  function drawHair(style, hair, p, rect, r) {
    if (style === "bald") { rect(9, 12, 2, 5, hair); rect(21, 12, 2, 5, hair); return; }
    rect(10, 5, 12, 4, hair); rect(9, 7, 1, 6, hair); rect(22, 7, 1, 6, hair); rect(11, 4, 10, 1, hair);
    if (style === "short") { rect(10, 9, 3, 1, hair); rect(19, 9, 3, 1, hair); }
    if (style === "side") { rect(10, 9, 7, 2, hair); }
    if (style === "curly") { for (let x = 9; x < 23; x += 2) { p(x, 4, hair); p(x + 1, 3, hair); } rect(9, 9, 2, 3, hair); rect(21, 9, 2, 3, hair); }
    if (style === "long") { rect(8, 8, 2, 15, hair); rect(22, 8, 2, 15, hair); rect(10, 9, 4, 2, hair); }
    if (style === "bob") { rect(8, 8, 2, 10, hair); rect(22, 8, 2, 10, hair); rect(10, 9, 12, 1, hair); }
    if (style === "bun") { rect(13, 1, 6, 4, hair); rect(10, 9, 2, 1, hair); rect(20, 9, 2, 1, hair); }
  }

  function clothes(c, r) {
    const party = c.party_color;
    const k = c.archetype;
    const none = () => {};
    if (c.status === "Unemployed") return { main: "#6c6f75", details: (p, rect) => { rect(14, 25, 4, 2, "#5a5d63"); } };
    if (c.status === "Student") return { main: pickR(r, ["#3a86ff", "#ff006e", "#8338ec", "#2a9d8f"]), details: (p, rect) => { rect(7, 25, 2, 7, "#5a3d2b"); } };
    switch (k) {
      case "urban_professional": return { main: "#2f3b52", details: (p, rect) => { rect(13, 25, 6, 6, "#f1f1f1"); rect(15, 25, 2, 6, party || "#b5323a"); p(14, 25, "#f1f1f1"); } };
      case "entrepreneur": return { main: "#3a3f47", details: (p, rect) => { rect(14, 25, 4, 1, "#2a2e34"); p(14, 27, "#bbb"); p(17, 27, "#bbb"); } };
      case "small_business": return { main: "#7a5c3a", details: (p, rect) => { rect(10, 26, 12, 6, "#e9e2d0"); rect(10, 25, 1, 1, "#e9e2d0"); rect(21, 25, 1, 1, "#e9e2d0"); } };
      case "industrial_worker": return { main: "#28406b", details: (p, rect) => { rect(7, 25, 6, 7, "#f2a33a"); rect(19, 25, 6, 7, "#f2a33a"); rect(7, 29, 6, 1, "#e6e6e6"); rect(19, 29, 6, 1, "#e6e6e6"); } };
      case "rural_traditionalist": return { main: "#8e2c2c", details: (p, rect) => { for (let x = 5; x < 27; x += 3) rect(x, 25, 1, 7, "#2a1a1a"); for (let y = 26; y < 32; y += 3) rect(5, y, 22, 1, "#2a1a1a"); } };
      case "public_servant": return { main: "#7fa7d9", details: (p, rect) => { p(12, 25, "#d33"); p(13, 26, "#d33"); p(14, 27, "#d33"); p(15, 28, "#d33"); rect(15, 29, 3, 2, "#ffffff"); } };
      case "green_idealist": return { main: "#4f8f4a", details: (p, rect) => { p(10, 27, "#a7e07a"); p(11, 26, "#a7e07a"); p(11, 27, "#6cc04a"); p(12, 28, "#6cc04a"); } };
      case "service_worker": return { main: "#c44d58", details: (p, rect) => { rect(9, 27, 4, 2, "#f1f1f1"); } };
      case "religious_conservative": return { main: "#6b5b7b", details: (p, rect) => { rect(15, 26, 1, 4, "#ffd166"); rect(14, 27, 3, 1, "#ffd166"); } };
      case "newcomer": return { main: pickR(r, ["#2a9d8f", "#e76f51", "#264653", "#8d6a9f"]), details: none };
      default: return { main: c.status === "Retired" ? "#8a7f6a" : "#555b66", details: none };
    }
  }

  function scene(name, season, r, p, rect) {
    const sky = { winter: "#aebfd1", spring: "#9fd3ff", summer: "#7cc6ff", autumn: "#c7b59c" }[season];
    const grass = { winter: "#e8eef2", spring: "#6fbf5a", summer: "#5aa04a", autumn: "#a88a3a" }[season];
    const outdoor = ["farm", "park", "street", "protest"].includes(name);
    switch (name) {
      case "kitchen":
        for (let y = 0; y < 32; y += 4) for (let x = 0; x < 32; x += 4) rect(x, y, 4, 4, ((x + y) / 4) % 2 ? "#d8e0e3" : "#c4ced2");
        rect(0, 4, 32, 2, "#8a6a4a"); rect(3, 1, 3, 3, "#e76f51"); rect(24, 1, 4, 3, "#2a9d8f"); break;
      case "office":
        rect(0, 0, 32, 32, "#d6dbe3"); rect(1, 1, 12, 14, "#9fc6ea"); for (let y = 2; y < 15; y += 2) rect(1, y, 12, 1, "#c7d6e6");
        rect(24, 3, 6, 5, "#3a3f47"); rect(25, 4, 4, 3, "#4cc9f0"); break;
      case "factory":
        rect(0, 0, 32, 32, "#5b5f66"); rect(0, 4, 32, 2, "#7a7f88"); rect(2, 0, 2, 20, "#6e737b");
        for (let x = 0; x < 32; x += 4) { rect(x, 30, 2, 2, "#f2c230"); rect(x + 2, 30, 2, 2, "#222"); }
        rect(24, 8, 6, 6, "#8a8f98"); rect(26, 10, 2, 2, "#5b5f66"); break;
      case "farm":
        rect(0, 0, 32, 18, sky); rect(26, 2, 4, 4, "#ffd166"); rect(0, 18, 32, 14, grass);
        for (let y = 20; y < 32; y += 3) rect(0, y, 32, 1, darker(grass, 0.85)); rect(1, 10, 6, 8, "#a33b2b"); rect(2, 8, 4, 2, "#7a2a1f"); break;
      case "shop":
        rect(0, 0, 32, 32, "#efe6d2"); for (let y = 2; y < 30; y += 7) { rect(0, y + 5, 32, 1, "#8a6a4a");
          for (let x = 1; x < 31; x += 3) rect(x, y + 2, 2, 3, pickR(r, ["#e76f51", "#2a9d8f", "#ffd166", "#4cc9f0", "#8338ec"])); } break;
      case "cafe":
        rect(0, 0, 32, 32, "#8c4b3a"); for (let y = 0; y < 32; y += 3) for (let x = (y / 3) % 2 ? 0 : 3; x < 32; x += 6) rect(x, y, 5, 2, "#9e5a47");
        rect(25, 0, 1, 5, "#222"); rect(23, 5, 5, 2, "#ffd166"); break;
      case "park":
        rect(0, 0, 32, 20, sky); rect(0, 20, 32, 12, grass); rect(3, 8, 8, 8, season === "autumn" ? "#d9822b" : season === "winter" ? "#dde6ec" : "#3e8e41");
        rect(6, 16, 2, 6, "#6e4a2f"); rect(24, 22, 7, 1, "#6e4a2f"); break;
      case "street":
        rect(0, 0, 32, 32, sky); rect(0, 6, 7, 26, "#7d7f8c"); rect(25, 2, 7, 30, "#8a7f9a"); rect(8, 12, 6, 20, "#9a8c7a");
        for (let y = 8; y < 30; y += 4) { p(2, y, "#ffd166"); p(4, y, "#ffd166"); p(27, y, "#ffd166"); p(29, y, "#ffd166"); } break;
      case "church":
        rect(0, 0, 32, 32, "#b8b2a6"); rect(3, 3, 8, 14, "#4b3f72"); rect(4, 2, 6, 1, "#4b3f72");
        rect(4, 5, 2, 4, "#e63946"); rect(8, 5, 2, 4, "#ffd166"); rect(4, 11, 2, 4, "#4cc9f0"); rect(8, 11, 2, 4, "#3aa655"); break;
      case "hospital":
        rect(0, 0, 32, 32, "#e3efe9"); rect(0, 20, 32, 2, "#9cc9b5"); rect(24, 2, 6, 6, "#ffffff"); rect(26, 3, 2, 4, "#e63946"); rect(25, 4, 4, 2, "#e63946"); break;
      case "school":
        rect(0, 0, 32, 32, "#d9c9a3"); rect(2, 2, 28, 12, "#2f5d3a"); rect(2, 14, 28, 1, "#8a6a4a");
        rect(4, 5, 7, 1, "#e8e8e8"); rect(4, 8, 10, 1, "#e8e8e8"); rect(18, 6, 8, 1, "#e8e8e8"); break;
      case "protest":
        rect(0, 0, 32, 32, sky); rect(0, 22, 32, 10, "#555");
        for (let x = 0; x < 32; x += 3) rect(x, 18 + (x % 2), 2, 5, "#3a3a46");
        rect(22, 2, 9, 6, "#f1f1f1"); rect(23, 3, 7, 1, "#e63946"); rect(23, 5, 5, 1, "#e63946"); rect(26, 8, 1, 10, "#6e4a2f"); break;
      case "bus":
        rect(0, 0, 32, 32, "#c9d3dd"); rect(1, 2, 12, 9, "#7cc6ff"); rect(19, 2, 12, 9, "#7cc6ff"); rect(15, 0, 1, 32, "#b0b8c0"); break;
      default: // home
        rect(0, 0, 32, 32, "#c9b79c"); rect(2, 3, 9, 9, "#7aa6c9"); rect(2, 7, 9, 1, "#e8e0d0"); rect(6, 3, 1, 9, "#e8e0d0");
        rect(23, 4, 6, 5, "#8a6a4a"); rect(24, 5, 4, 3, "#e9c46a"); rect(0, 26, 32, 6, "#a8957a");
    }
    if (season === "winter" && outdoor) for (let i = 0; i < 18; i++) p(Math.floor(r() * 32), Math.floor(r() * 20), "#ffffff");
  }

  return { draw };
})();
