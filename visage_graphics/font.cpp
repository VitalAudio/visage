/* Copyright Vital Audio, LLC
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#include "font.h"

#include "emoji.h"
#include "gpu/gpu.h"
#include "visage_utils/file_system.h"
#include "visage_utils/thread_utils.h"

#include <algorithm>
#include <freetype/freetype.h>
#include <set>
#include <vector>

namespace visage {
  FontCache* FontCache::instance() {
    static FontCache cache;
    return &cache;
  }

  EmojiRasterizer& EmojiRasterizer::instance() {
    static EmojiRasterizer instance;
    return instance;
  }

  class FreeTypeLibrary {
  public:
    static FreeTypeLibrary& instance() {
      static FreeTypeLibrary instance;
      return instance;
    }

    static FT_Face newMemoryFace(const unsigned char* data, int data_size) {
      FT_Face face = nullptr;
      if (FT_New_Memory_Face(instance().library_, data, data_size, 0, &face))
        return nullptr;

      instance().faces_.insert(face);
      return face;
    }

    static FT_Face newFileFace(const std::string& path, int index) {
      FT_Face face = nullptr;
      if (FT_New_Face(instance().library_, path.c_str(), index, &face))
        return nullptr;

      instance().faces_.insert(face);
      return face;
    }

    static void doneFace(FT_Face face) {
      if (face == nullptr)
        return;

      VISAGE_ASSERT(instance().faces_.count(face));
      if (instance().faces_.count(face) == 0)
        return;

      FT_Done_Face(face);
      instance().faces_.erase(face);
    }

  private:
    FreeTypeLibrary() { FT_Init_FreeType(&library_); }
    ~FreeTypeLibrary() {
      for (FT_Face face : faces_)
        FT_Done_Face(face);
      FT_Done_FreeType(library_);
    }

    std::set<FT_Face> faces_;
    FT_Library library_ = nullptr;
  };

  static std::string packedFontId(const std::string& type_face_id, int size) {
    return type_face_id + " - " + std::to_string(size);
  }

  class TypeFace {
  public:
    TypeFace(const TypeFace&) = delete;
    TypeFace& operator=(const TypeFace&) = delete;

    TypeFace(int size, const unsigned char* data, int data_size) {
      face_ = FreeTypeLibrary::newMemoryFace(data, data_size);
      if (face_)
        FT_Set_Pixel_Sizes(face_, 0, std::max(0, size));
    }

    TypeFace(int size, const std::string& path, int index) {
      face_ = FreeTypeLibrary::newFileFace(path, index);
      if (face_)
        FT_Set_Pixel_Sizes(face_, 0, std::max(0, size));
    }

    ~TypeFace() { FreeTypeLibrary::doneFace(face_); }

    int numGlyphs() const { return face_ ? face_->num_glyphs : 0; }
    std::string familyName() const { return face_ && face_->family_name ? face_->family_name : ""; }
    std::string styleName() const { return face_ && face_->style_name ? face_->style_name : ""; }

    int glyphIndex(char32_t character) const {
      return face_ ? FT_Get_Char_Index(face_, character) : 0;
    }
    bool hasCharacter(char32_t character) const { return glyphIndex(character); }
    int lineHeight() const { return face_ ? face_->size->metrics.height >> 6 : 0; }

    FT_GlyphSlot characterInfo(char32_t character) const {
      FT_Load_Char(face_, character, 0);
      return face_->glyph;
    }

    FT_GlyphSlot characterRasterData(char32_t character) const {
      FT_Load_Char(face_, character, FT_LOAD_RENDER);
      return face_->glyph;
    }

    FT_Face face() const { return face_; }

  private:
    FT_Face face_ = nullptr;
  };

  class PackedFont {
  public:
    static constexpr int kChannels = 4;

    PackedFont(const std::string& type_face_id, int size, const unsigned char* data, int data_size) :
        type_face_id_(type_face_id), id_(packedFontId(type_face_id, size)), size_(size),
        data_(data), data_size_(data_size) {
      type_face_ = std::make_unique<TypeFace>(size, data, data_size);
      packed_glyphs_['\n'] = Font::kNullPackedGlyph;
    }

    ~PackedFont() {
      if (gpu::isValid(texture_handle_))
        gpu::destroy(texture_handle_);
      type_face_ = nullptr;
    }

    void releaseTexture() {
      if (gpu::isValid(texture_handle_)) {
        gpu::destroy(texture_handle_);
        texture_handle_ = {};
      }
    }

    void resize() {
      releaseTexture();

      atlas_map_.pack();
      for (auto& glyph : packed_glyphs_) {
        if (glyph.second.width == 0)
          continue;

        const PackedRect& rect = atlas_map_.rectForId(glyph.first);
        glyph.second.atlas_left = rect.x;
        glyph.second.atlas_top = rect.y;
      }
    }

    void rasterizeGlyph(char32_t character, PackedGlyph* packed_glyph) {
      int size = packed_glyph->width * packed_glyph->height;
      if (size == 0)
        return;

      std::unique_ptr<unsigned int[]> texture = std::make_unique<unsigned int[]>(size);
      if (packed_glyph->type_face) {
        const FT_Bitmap& bitmap = packed_glyph->type_face->characterRasterData(character)->bitmap;
        bool mono = bitmap.pixel_mode == FT_PIXEL_MODE_MONO;
        bool supported = mono || bitmap.pixel_mode == FT_PIXEL_MODE_GRAY;
        int height = supported ? std::min<int>(packed_glyph->height, bitmap.rows) : 0;
        int width = std::min<int>(packed_glyph->width, bitmap.width);
        for (int y = 0; y < height; ++y) {
          const unsigned char* row = bitmap.buffer + y * bitmap.pitch;
          for (int x = 0; x < width; ++x) {
            unsigned char value = mono ? ((row[x / 8] >> (7 - x % 8)) & 1) * 0xff : row[x];
            texture[y * packed_glyph->width + x] = value * 0x01010101u;
          }
        }
      }
      else {
        EmojiRasterizer::instance().drawIntoBuffer(character, size_, packed_glyph->width,
                                                   texture.get(), packed_glyph->width, 0, 0);
        packed_glyph->colored = std::any_of(texture.get(), texture.get() + size, [](unsigned int pixel) {
          return pixel != (pixel >> 24) * 0x01010101u;
        });
      }

      gpu::updateTexture2D(texture_handle_, packed_glyph->atlas_left, packed_glyph->atlas_top,
                           packed_glyph->width, packed_glyph->height,
                           gpu::copy(texture.get(), size * kChannels));
    }

    PackedGlyph* packCharacterGlyph(PackedGlyph* packed_glyph, const TypeFace* type_face, char32_t character) {
      static constexpr float kAdvanceMult = 1.0f / (1 << 6);

      FT_GlyphSlot glyph = type_face->characterInfo(character);
      packed_glyph->width = glyph->bitmap.width;
      packed_glyph->height = glyph->bitmap.rows;
      packed_glyph->x_offset = glyph->bitmap_left;
      packed_glyph->y_offset = glyph->bitmap_top;
      packed_glyph->x_advance = glyph->advance.x * kAdvanceMult;
      packed_glyph->type_face = type_face;

      packGlyph(packed_glyph, character);
      return packed_glyph;
    }

    PackedGlyph* packEmojiGlyph(PackedGlyph* packed_glyph, char32_t emoji) {
      int raster_width = lineHeight();
      packed_glyph->width = raster_width;
      packed_glyph->height = raster_width;
      packed_glyph->x_offset = 0;
      packed_glyph->y_offset = size_;
      packed_glyph->x_advance = raster_width;

      packGlyph(packed_glyph, emoji);
      return packed_glyph;
    }

    const PackedGlyph* packedGlyph(char32_t character) {
      PackedGlyph* packed_glyph = &packed_glyphs_[character];
      if (packed_glyph->atlas_left >= 0)
        return packed_glyph;

      if (type_face_->hasCharacter(character))
        return packCharacterGlyph(packed_glyph, type_face_.get(), character);

#if VISAGE_LINUX
      if (const TypeFace* fallback = fallbackTypeFace(character))
        return packCharacterGlyph(packed_glyph, fallback, character);
#endif

      return packEmojiGlyph(packed_glyph, character);
    }

    void checkInit() {
      if (!gpu::isValid(texture_handle_)) {
        texture_handle_ = gpu::createTexture2D(atlas_map_.width(), atlas_map_.height(),
                                               gpu::TextureFormat::BGRA8);
        int width = atlas_map_.width();
        int height = atlas_map_.height();
        std::unique_ptr<unsigned int[]> clear = std::make_unique<unsigned int[]>(width * height);
        gpu::updateTexture2D(texture_handle_, 0, 0, width, height,
                             gpu::copy(clear.get(), width * height * kChannels));

        for (auto& glyph : packed_glyphs_)
          rasterizeGlyph(glyph.first, &glyph.second);
      }
    }

    int atlasWidth() const { return atlas_map_.width(); }
    int atlasHeight() const { return atlas_map_.height(); }
    gpu::TextureHandle& textureHandle() { return texture_handle_; }
    int lineHeight() const { return type_face_->lineHeight(); }
    int size() const { return size_; }
    const unsigned char* data() const { return data_; }
    int dataSize() const { return data_size_; }
    const std::string& typeFaceId() const { return type_face_id_; }
    const std::string& id() const { return id_; }

  private:
#if VISAGE_LINUX
    const TypeFace* fallbackTypeFace(char32_t character) {
      if (type_face_->face() == nullptr)
        return nullptr;

      const FallbackFont& fallback = EmojiRasterizer::instance().fallbackFont(character);
      if (fallback.path.empty())
        return nullptr;

      std::unique_ptr<TypeFace>& type_face = fallback_type_faces_[{ fallback.path, fallback.index }];
      if (type_face == nullptr)
        type_face = std::make_unique<TypeFace>(size_, fallback.path, fallback.index);
      return type_face->hasCharacter(character) ? type_face.get() : nullptr;
    }
#endif

    void packGlyph(PackedGlyph* packed_glyph, char32_t character) {
      if (!atlas_map_.addRect(character, packed_glyph->width, packed_glyph->height))
        resize();

      const PackedRect& rect = atlas_map_.rectForId(character);
      packed_glyph->atlas_left = rect.x;
      packed_glyph->atlas_top = rect.y;

      if (gpu::isValid(texture_handle_))
        rasterizeGlyph(character, packed_glyph);
    }

    PackedAtlasMap<char32_t> atlas_map_;
    std::unique_ptr<TypeFace> type_face_;
    std::string type_face_id_;
    std::string id_;
    int size_ = 0;
    const unsigned char* data_ = nullptr;
    int data_size_ = 0;

    std::map<char32_t, PackedGlyph> packed_glyphs_;
    std::map<std::pair<std::string, int>, std::unique_ptr<TypeFace>> fallback_type_faces_;
    gpu::TextureHandle texture_handle_ = {};
  };

  bool Font::hasNewLine(const char32_t* string, int length) {
    for (int i = 0; i < length; ++i) {
      if (isNewLine(string[i]))
        return true;
    }
    return false;
  }

  Font::Font(float size, const unsigned char* font_data, int data_size, float dpi_scale) :
      size_(size), dpi_scale_(dpi_scale) {
    native_size_ = std::round(size * (dpi_scale ? dpi_scale : 1.0f));
    packed_font_ = FontCache::loadPackedFont(native_size_, font_data, data_size);
  }

  Font::Font(float size, const EmbeddedFile& file, float dpi_scale) :
      size_(size), dpi_scale_(dpi_scale) {
    native_size_ = std::round(size * (dpi_scale ? dpi_scale : 1.0f));
    packed_font_ = FontCache::loadPackedFont(native_size_, file);
  }

  Font::Font(float size, const std::string& file_path, float dpi_scale) :
      size_(size), dpi_scale_(dpi_scale) {
    native_size_ = std::round(size * (dpi_scale ? dpi_scale : 1.0f));
    packed_font_ = FontCache::loadPackedFont(native_size_, file_path);
  }

  Font::Font(float size, const PackedFont* packed_font, float dpi_scale) :
      size_(size), dpi_scale_(dpi_scale) {
    native_size_ = std::round(size * (dpi_scale ? dpi_scale : 1.0f));
    packed_font_ = FontCache::loadPackedFont(native_size_, packed_font);
  }

  Font::Font(const Font& other) {
    size_ = other.size_;
    native_size_ = other.native_size_;
    dpi_scale_ = other.dpi_scale_;
    packed_font_ = FontCache::loadPackedFont(other.packed_font_);
  }

  Font& Font::operator=(const Font& other) {
    Font copy(other);
    std::swap(size_, copy.size_);
    std::swap(native_size_, copy.native_size_);
    std::swap(dpi_scale_, copy.dpi_scale_);
    std::swap(packed_font_, copy.packed_font_);
    return *this;
  }

  Font::~Font() {
    if (packed_font_)
      FontCache::returnPackedFont(packed_font_);
  }

  Font Font::withDpiScale(float dpi_scale) const {
    return { size_, packed_font_, dpi_scale };
  }

  Font Font::withSize(float size) const {
    return { size, packed_font_, dpi_scale_ };
  }

  const PackedGlyph* Font::packedGlyph(char32_t character) const {
    return packed_font_ ? packed_font_->packedGlyph(character) : &kNullPackedGlyph;
  }

  int Font::nativeWidthOverflowIndex(const char32_t* string, int string_length, float width,
                                     bool round, int character_override) const {
    float string_width = 0;
    for (int i = 0; i < string_length; ++i) {
      char32_t character = string[i];
      if (character_override)
        character = character_override;
      const PackedGlyph* packed_char = &kNullPackedGlyph;
      if (!isIgnored(character))
        packed_char = packedGlyph(character);

      float advance = packed_char->x_advance;
      float break_point = advance;
      if (round)
        break_point = advance * 0.5f;

      if (string_width + break_point > width)
        return i;

      string_width += advance;
    }

    return string_length;
  }

  float Font::nativeStringWidth(const char32_t* string, int length, int character_override) const {
    if (length <= 0)
      return 0.0f;

    if (character_override) {
      float advance = packedGlyph(character_override)->x_advance;
      return advance * length;
    }

    float width = 0.0f;
    for (int i = 0; i < length; ++i) {
      if (!isNewLine(string[i]) && !isIgnored(string[i]))
        width += packedGlyph(string[i])->x_advance;
    }

    return width;
  }

  void Font::setVertexPositions(FontAtlasQuad* quads, const char32_t* text, int length, float x,
                                float y, float width, float height, Justification justification,
                                int character_override) const {
    if (length <= 0)
      return;

    float string_width = nativeStringWidth(text, length, character_override);
    float pen_x = x + (width - string_width) * 0.5f;
    float pen_y = y + static_cast<int>((height + nativeCapitalHeight()) * 0.5f);

    if (justification & kLeft)
      pen_x = x;
    else if (justification & kRight)
      pen_x = x + width - string_width;

    if (justification & kTop)
      pen_y = y + static_cast<int>((nativeCapitalHeight() + nativeLineHeight()) * 0.5f);
    else if (justification & kBottom)
      pen_y = y + static_cast<int>(height);

    for (int i = 0; i < length; ++i) {
      char32_t character = character_override ? character_override : text[i];
      const PackedGlyph* packed_glyph = &kNullPackedGlyph;
      if (!isIgnored(character))
        packed_glyph = packedGlyph(character);

      quads[i].packed_glyph = packed_glyph;
      quads[i].x = pen_x + packed_glyph->x_offset;
      quads[i].y = pen_y - packed_glyph->y_offset;
      quads[i].width = packed_glyph->width;
      quads[i].height = packed_glyph->height;

      pen_x += packed_glyph->x_advance;
    }
  }

  std::vector<int> Font::nativeLineBreaks(const char32_t* string, int length, float width) const {
    std::vector<int> line_breaks;
    int break_index = 0;
    while (break_index < length) {
      int overflow_index = nativeWidthOverflowIndex(string + break_index, length - break_index, width) +
                           break_index;
      if (overflow_index == length && !hasNewLine(string + break_index, overflow_index - break_index))
        break;

      int next_break_index = overflow_index;
      while (next_break_index < length && next_break_index > break_index &&
             isPrintable(string[next_break_index - 1])) {
        next_break_index--;
      }

      if (next_break_index == break_index)
        next_break_index = overflow_index;

      for (int i = break_index; i < next_break_index; ++i) {
        if (isNewLine(string[i]))
          next_break_index = i + 1;
      }

      next_break_index = std::max(next_break_index, break_index + 1);
      line_breaks.push_back(next_break_index);
      break_index = next_break_index;
    }

    return line_breaks;
  }

  void Font::setMultiLineVertexPositions(FontAtlasQuad* quads, const char32_t* text, int length,
                                         float x, float y, float width, float height,
                                         Justification justification) const {
    int line_height = nativeLineHeight();
    std::vector<int> line_breaks = nativeLineBreaks(text, length, width);
    line_breaks.push_back(length);

    Justification line_justification = kTop;
    if (justification & kLeft)
      line_justification = kTopLeft;
    else if (justification & kRight)
      line_justification = kTopRight;

    int text_height = line_height * line_breaks.size();
    int line_y = y + 0.5 * (height - text_height);
    if (justification & kTop)
      line_y = y;
    else if (justification & kBottom)
      line_y = y + height - text_height;

    int last_break = 0;
    for (int line_break : line_breaks) {
      int line_length = line_break - last_break;
      setVertexPositions(quads + last_break, text + last_break, line_length, x, line_y, width,
                         height, line_justification);
      last_break = line_break;
      line_y += line_height;
    }
  }

  int Font::nativeLineHeight() const {
    return packed_font_ ? packed_font_->lineHeight() : 0;
  }

  float Font::nativeCapitalHeight() const {
    return packedGlyph('T')->y_offset;
  }

  float Font::nativeLowerDipHeight() const {
    const PackedGlyph* glyph = packedGlyph('y');
    return glyph->height - glyph->y_offset;
  }

  int Font::atlasWidth() const {
    return packed_font_ ? packed_font_->atlasWidth() : 0;
  }

  int Font::atlasHeight() const {
    return packed_font_ ? packed_font_->atlasHeight() : 0;
  }

  const gpu::TextureHandle& Font::textureHandle() const {
    static const gpu::TextureHandle kInvalidHandle = {};
    if (packed_font_ == nullptr)
      return kInvalidHandle;

    packed_font_->checkInit();
    return packed_font_->textureHandle();
  }

  FontCache::FontCache() {
    FreeTypeLibrary::instance();
  }

  FontCache::~FontCache() {
    destroyed() = true;
  }

  PackedFont* FontCache::loadPackedFont(int size, const std::string& file_path) {
    std::string type_face_id = "file: " + file_path;
    std::string id = packedFontId(type_face_id, size);
    if (instance()->cache_.count(id))
      return instance()->incrementPackedFont(id);

    File file(file_path);
    size_t file_size = 0;
    std::unique_ptr<unsigned char[]> data = loadFileData(file, file_size);
    return instance()->createOrLoadPackedFont(type_face_id, size, data.get(), file_size);
  }

  PackedFont* FontCache::loadPackedFont(const PackedFont* packed_font) {
    if (packed_font == nullptr)
      return nullptr;
    return instance()->incrementPackedFont(packed_font->id());
  }

  PackedFont* FontCache::loadPackedFont(int size, const PackedFont* packed_font) {
    if (packed_font == nullptr)
      return nullptr;
    return instance()->createOrLoadPackedFont(packed_font->typeFaceId(), size, packed_font->data(),
                                              packed_font->dataSize());
  }

  PackedFont* FontCache::loadPackedFont(int size, const unsigned char* font_data, int data_size) {
    if (font_data == nullptr)
      return nullptr;

    const unsigned char* stored_data = instance()->storedTypeFaceData(font_data, data_size).data;
    std::string type_face_id = "data: " + std::to_string(reinterpret_cast<uintptr_t>(stored_data));
    return instance()->createOrLoadPackedFont(type_face_id, size, stored_data, data_size);
  }

  PackedFont* FontCache::incrementPackedFont(const std::string& id) {
    ref_count_[cache_[id].get()]++;
    return cache_[id].get();
  }

  FontCache::TypeFaceData FontCache::storedTypeFaceData(const unsigned char* data, int data_size) {
    TypeFaceData type_face_data(data, data_size);
    auto it = type_face_data_lookup_.find(type_face_data);
    if (it == type_face_data_lookup_.end()) {
      auto saved_data = std::make_unique<unsigned char[]>(data_size);
      if (data_size)
        std::memcpy(saved_data.get(), data, data_size);
      type_face_data.data = saved_data.get();
      it = type_face_data_lookup_.emplace(type_face_data, std::move(saved_data)).first;
    }
    return it->first;
  }

  PackedFont* FontCache::createOrLoadPackedFont(const std::string& type_face_id, int size,
                                                const unsigned char* font_data, int data_size) {
    VISAGE_ASSERT(Thread::isMainThread());

    std::string id = packedFontId(type_face_id, size);
    if (cache_.count(id) == 0) {
      TypeFaceData type_face_data = storedTypeFaceData(font_data, data_size);
      type_face_data_ref_count_[type_face_data]++;
      cache_[id] = std::make_unique<PackedFont>(type_face_id, size, type_face_data.data, data_size);
    }

    return incrementPackedFont(id);
  }

  void FontCache::decrementPackedFont(PackedFont* packed_font) {
    VISAGE_ASSERT(Thread::isMainThread());
    ref_count_[packed_font]--;
    int count = ref_count_[packed_font];
    has_stale_fonts_ = has_stale_fonts_ || count == 0;
    VISAGE_ASSERT(ref_count_[packed_font] >= 0);
  }

  void FontCache::releaseTextures() {
    for (auto& packed_font : instance()->cache_)
      packed_font.second->releaseTexture();
  }

  void FontCache::removeStaleFonts() {
    for (auto it = ref_count_.begin(); it != ref_count_.end();) {
      if (it->second)
        ++it;
      else {
        TypeFaceData type_face_data(it->first->data(), it->first->dataSize());
        cache_.erase(it->first->id());
        it = ref_count_.erase(it);

        type_face_data_ref_count_[type_face_data]--;
        if (type_face_data_ref_count_[type_face_data] == 0) {
          type_face_data_ref_count_.erase(type_face_data);
          type_face_data_lookup_.erase(type_face_data);
        }
      }
    }
    has_stale_fonts_ = false;
  }
}