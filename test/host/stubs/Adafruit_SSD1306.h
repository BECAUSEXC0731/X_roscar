#pragma once
constexpr int SSD1306_SWITCHCAPVCC = 2, SSD1306_WHITE = 1;
constexpr uint8_t SSD1306_PAGEADDR = 0x22, SSD1306_COLUMNADDR = 0x21;
struct Adafruit_SSD1306 {
    uint8_t pixels[1024];
    Adafruit_SSD1306(int,int,TwoWire*,int,int,int) {}
    bool begin(int,int) { return true; }
    void clearDisplay() {
        for (unsigned i = 0; i < sizeof(pixels); ++i) pixels[i] = i / 64;
    }
    uint8_t *getBuffer() { return pixels; }
    void setTextSize(int) {}
    void setTextColor(int) {}
    void cp437(bool) {}
    void display() {}
    void setCursor(int,int) {}
    void println(const char*) {}
    void print(const char*) {}
    void drawRect(int,int,int,int,int) {}
    void fillRect(int,int,int,int,int) {}
};
