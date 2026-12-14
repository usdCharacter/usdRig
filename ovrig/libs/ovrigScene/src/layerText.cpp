#include "layerText.h"

#include "pxr/base/tf/errorMark.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/schema.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <set>
#include <tuple>

namespace ovrig {

namespace {

std::string
LayerName(const SdfLayerHandle &layer)
{
    std::string name = TfGetBaseName(layer->GetIdentifier());
    if (name.empty() || layer->IsAnonymous()) {
        name = layer->GetDisplayName();
    }
    return name.empty() ? layer->GetIdentifier() : name;
}

// ---- Scanning exported text --------------------------------------------

struct Token {
    enum Kind { End, Line, Word, String, Mark, Other } kind = End;
    std::string text; // a word, a string's content, or the one mark
    TextPlace at;
};

// The tokens of usda text that the structure hangs on. Strings, asset
// paths and path references are one token each, so a brace inside one is
// never structure.
class Lexer {
public:
    explicit Lexer(const std::string &text) : _text(text)
    {
    }

    Token Next()
    {
        SkipBlank();
        Token token;
        token.at = TextPlace{_line, uint32_t(_pos - _lineStart) + 1};
        if (_pos >= _text.size()) {
            return token;
        }
        const char c = _text[_pos];
        if (c == '\n') {
            Advance(1);
            token.kind = Token::Line;
        } else if (c == '"' || c == '\'') {
            token.kind = Token::String;
            token.text = Quoted(c);
        } else if (c == '@') {
            token.kind = Token::Other;
            const bool triple = _text.compare(_pos, 3, "@@@") == 0;
            Advance(triple ? 3 : 1);
            while (_pos < _text.size() && _text[_pos] != '\n') {
                if (triple ? _text.compare(_pos, 3, "@@@") == 0
                           : _text[_pos] == '@') {
                    Advance(triple ? 3 : 1);
                    while (triple && _pos < _text.size() &&
                           _text[_pos] == '@') {
                        Advance(1);
                    }
                    break;
                }
                Advance(1);
            }
        } else if (c == '<') {
            token.kind = Token::Other;
            while (_pos < _text.size() && _text[_pos] != '\n' &&
                   _text[_pos] != '>') {
                Advance(1);
            }
            Advance(1);
        } else if (IsWord(c)) {
            token.kind = Token::Word;
            const size_t start = _pos;
            while (_pos < _text.size() &&
                   (IsWord(_text[_pos]) || _text[_pos] == ':' ||
                    std::isdigit(static_cast<unsigned char>(_text[_pos])))) {
                Advance(1);
            }
            token.text = _text.substr(start, _pos - start);
        } else if (std::strchr("{}()[]=.", c)) {
            token.kind = Token::Mark;
            token.text = std::string(1, c);
            Advance(1);
        } else {
            token.kind = Token::Other;
            Advance(1);
        }
        return token;
    }

private:
    static bool IsWord(char c)
    {
        return std::isalpha(static_cast<unsigned char>(c)) || c == '_';
    }

    void Advance(size_t count)
    {
        for (size_t i = 0; i < count && _pos < _text.size(); ++i, ++_pos) {
            if (_text[_pos] == '\n') {
                ++_line;
                _lineStart = _pos + 1;
            }
        }
    }

    void SkipBlank()
    {
        while (_pos < _text.size()) {
            const char c = _text[_pos];
            if (c == ' ' || c == '\t' || c == '\r' || c == ';' || c == ',') {
                Advance(1);
            } else if (c == '#') {
                while (_pos < _text.size() && _text[_pos] != '\n') {
                    Advance(1);
                }
            } else {
                break;
            }
        }
    }

    std::string Quoted(char quote)
    {
        const bool triple = _text.compare(_pos, 3, std::string(3, quote)) == 0;
        Advance(triple ? 3 : 1);
        std::string content;
        while (_pos < _text.size()) {
            const char c = _text[_pos];
            if (c == '\\' && _pos + 1 < _text.size()) {
                content += _text[_pos + 1];
                Advance(2);
            } else if (triple
                           ? _text.compare(_pos, 3, std::string(3, quote)) == 0
                           : c == quote) {
                Advance(triple ? 3 : 1);
                break;
            } else if (c == '\n' && !triple) {
                break;
            } else {
                content += c;
                Advance(1);
            }
        }
        return content;
    }

    const std::string &_text;
    size_t _pos = 0;
    uint32_t _line = 1;
    size_t _lineStart = 0;
};

class Scanner {
public:
    explicit Scanner(const std::string &text) : _lexer(text)
    {
        Step();
    }

    std::map<SdfPath, TextPlace> Run()
    {
        Body(SdfPath::AbsoluteRootPath(), true);
        return std::move(_found);
    }

private:
    void Step()
    {
        _token = _lexer.Next();
    }

    bool Is(const char *mark) const
    {
        return _token.kind == Token::Mark && _token.text == mark;
    }

    void Record(const SdfPath &path, const TextPlace &at)
    {
        if (!path.IsEmpty()) {
            _found.emplace(path, at);
        }
    }

    // Skips a bracketed run, which the current token opens.
    void Balanced()
    {
        int depth = 0;
        do {
            if (Is("(") || Is("[") || Is("{")) {
                ++depth;
            } else if (Is(")") || Is("]") || Is("}")) {
                --depth;
            }
            Step();
        } while (depth > 0 && _token.kind != Token::End);
    }

    // Skips to the end of a statement: the line it ends on.
    void Statement()
    {
        while (_token.kind != Token::End && _token.kind != Token::Line) {
            if (Is("(") || Is("[") || Is("{")) {
                Balanced();
            } else if (Is("}") || Is(")") || Is("]")) {
                return;
            } else {
                Step();
            }
        }
    }

    void SkipLines()
    {
        while (_token.kind == Token::Line) {
            Step();
        }
    }

    // Optional metadata, then the braces of a prim or a variant.
    void Block(const SdfPath &path)
    {
        SkipLines();
        if (Is("(")) {
            Balanced();
            SkipLines();
        }
        if (Is("{")) {
            Step();
            Body(path, false);
            if (Is("}")) {
                Step();
            }
        }
    }

    void VariantSet(const SdfPath &prim, const std::string &set)
    {
        while (_token.kind != Token::End && !Is("}")) {
            if (_token.kind == Token::String) {
                const SdfPath variant =
                    prim.AppendVariantSelection(set, _token.text);
                Record(variant, _token.at);
                Step();
                Block(variant);
            } else {
                Step();
            }
        }
        if (Is("}")) {
            Step();
        }
    }

    void Property(const SdfPath &owner, const TextPlace &at)
    {
        static const std::set<std::string> lead{"custom", "uniform", "varying",
                                                "config", "add",     "delete",
                                                "append", "prepend", "reorder"};
        while (_token.kind == Token::Word && lead.count(_token.text)) {
            Step();
        }
        if (_token.kind != Token::Word) {
            return Statement();
        }
        if (_token.text != "rel") {
            // The value type, with its brackets when it is an array.
            Step();
            if (Is("[")) {
                Balanced();
            }
        } else {
            Step();
        }
        if (_token.kind == Token::Word &&
            SdfPath::IsValidNamespacedIdentifier(_token.text)) {
            Record(owner.AppendProperty(TfToken(_token.text)), at);
        }
        Statement();
    }

    void Body(const SdfPath &owner, bool root)
    {
        while (_token.kind != Token::End && !Is("}")) {
            if (_token.kind == Token::Line) {
                Step();
                continue;
            }
            const TextPlace at = _token.at;
            if (_token.kind != Token::Word) {
                // A layer's own metadata, or something no spec starts with.
                if (Is("(") || Is("[") || Is("{")) {
                    Balanced();
                } else {
                    Step();
                }
                continue;
            }
            const std::string word = _token.text;
            if (word == "def" || word == "over" || word == "class") {
                Step();
                if (_token.kind == Token::Word) {
                    Step(); // the prim's type
                }
                if (_token.kind != Token::String ||
                    !SdfPath::IsValidIdentifier(_token.text)) {
                    Statement();
                    continue;
                }
                const SdfPath prim = owner.AppendChild(TfToken(_token.text));
                Record(prim, at);
                Step();
                Block(prim);
            } else if (word == "variantSet" && !root) {
                Step();
                if (_token.kind != Token::String) {
                    Statement();
                    continue;
                }
                const std::string set = _token.text;
                Record(owner.AppendVariantSelection(set, std::string()), at);
                Step();
                if (Is("=")) {
                    Step();
                }
                SkipLines();
                if (Is("{")) {
                    Step();
                    VariantSet(owner, set);
                }
            } else if (root) {
                Statement();
            } else {
                // `reorder nameChildren` and `reorder properties` order
                // specs and are none themselves.
                Property(owner, at);
            }
        }
    }

    Lexer _lexer;
    Token _token;
    std::map<SdfPath, TextPlace> _found;
};

// ---- Parse errors -------------------------------------------------------

bool
Digits(const std::string &text, size_t *pos, uint32_t *out)
{
    const size_t start = *pos;
    uint64_t value = 0;
    while (*pos < text.size() &&
           std::isdigit(static_cast<unsigned char>(text[*pos]))) {
        value = value * 10 + uint64_t(text[*pos] - '0');
        ++*pos;
    }
    *out = uint32_t(std::min<uint64_t>(value, UINT32_MAX));
    return *pos > start;
}

// The usda parser says `<layer>:<line>:<column>(<byte>): <message>`, the
// layer empty for text and the byte count left out by some builds.
bool
Located(const std::string &commentary, TextError *out)
{
    for (size_t at = commentary.find(':'); at != std::string::npos;
         at = commentary.find(':', at + 1)) {
        size_t pos = at + 1;
        uint32_t line = 0;
        uint32_t column = 0;
        if (!Digits(commentary, &pos, &line) || pos >= commentary.size() ||
            commentary[pos] != ':') {
            continue;
        }
        ++pos;
        if (!Digits(commentary, &pos, &column)) {
            continue;
        }
        if (pos < commentary.size() && commentary[pos] == '(') {
            const size_t close = commentary.find(')', pos);
            pos = close == std::string::npos ? pos : close + 1;
        }
        if (pos < commentary.size() && commentary[pos] == ':') {
            ++pos;
        }
        out->line = line;
        out->column = column;
        out->message = TfStringTrim(commentary.substr(pos));
        return true;
    }
    return false;
}

// ---- Differences --------------------------------------------------------

bool
IsChildren(const TfToken &field)
{
    const std::vector<TfToken> &keys = SdfChildrenKeys->allTokens;
    return std::find(keys.begin(), keys.end(), field) != keys.end();
}

std::vector<TfToken>
Names(const SdfLayerHandle &layer, const SdfPath &path, const TfToken &key)
{
    const VtValue value = layer->GetField(path, key);
    return value.IsHolding<std::vector<TfToken>>()
               ? value.UncheckedGet<std::vector<TfToken>>()
               : std::vector<TfToken>();
}

SdfPath
ChildPath(const SdfPath &path, const TfToken &key, const TfToken &name)
{
    if (key == SdfChildrenKeys->PrimChildren) {
        return path.AppendChild(name);
    }
    if (key == SdfChildrenKeys->PropertyChildren) {
        return path.AppendProperty(name);
    }
    if (key == SdfChildrenKeys->VariantSetChildren) {
        return path.AppendVariantSelection(name.GetString(), std::string());
    }
    return path.GetParentPath().AppendVariantSelection(
        path.GetVariantSelection().first, name.GetString());
}

// A spec's fields that are values, sorted; what it holds below it is not.
std::vector<TfToken>
ValueFields(const SdfLayerHandle &layer, const SdfPath &path)
{
    std::vector<TfToken> fields = layer->ListFields(path);
    fields.erase(std::remove_if(fields.begin(), fields.end(), IsChildren),
                 fields.end());
    std::sort(fields.begin(), fields.end());
    return fields;
}

bool
SameTargets(const SdfLayerHandle &a, const SdfLayerHandle &b,
            const SdfPath &path)
{
    for (const TfToken &key : {SdfChildrenKeys->ConnectionChildren,
                               SdfChildrenKeys->RelationshipTargetChildren,
                               SdfChildrenKeys->MapperChildren}) {
        if (a->GetField(path, key) != b->GetField(path, key)) {
            return false;
        }
    }
    return true;
}

bool
DeepEqual(const SdfLayerHandle &a, const SdfLayerHandle &b, const SdfPath &path)
{
    if (a->GetSpecType(path) != b->GetSpecType(path)) {
        return false;
    }
    const std::vector<TfToken> fields = ValueFields(a, path);
    if (fields != ValueFields(b, path) || !SameTargets(a, b, path)) {
        return false;
    }
    for (const TfToken &field : fields) {
        if (a->GetField(path, field) != b->GetField(path, field)) {
            return false;
        }
    }
    for (const TfToken &key :
         {SdfChildrenKeys->PrimChildren, SdfChildrenKeys->PropertyChildren,
          SdfChildrenKeys->VariantSetChildren,
          SdfChildrenKeys->VariantChildren}) {
        std::vector<TfToken> mine = Names(a, path, key);
        std::vector<TfToken> theirs = Names(b, path, key);
        if (key != SdfChildrenKeys->PrimChildren) {
            std::sort(mine.begin(), mine.end());
            std::sort(theirs.begin(), theirs.end());
        }
        if (mine != theirs) {
            return false;
        }
        for (const TfToken &name : mine) {
            if (!DeepEqual(a, b, ChildPath(path, key, name))) {
                return false;
            }
        }
    }
    return true;
}

void
Replace(const SdfPath &path, std::vector<TextOp> *ops)
{
    TextOp op;
    op.kind = TextOp::Replace;
    op.path = path;
    ops->push_back(std::move(op));
}

// The fields of one spec that differ, as field operations. False when one
// of them is a field `whole` names, which needs the spec replaced.
bool
DiffFields(const SdfLayerHandle &edited, const SdfLayerHandle &live,
           const SdfPath &path, const std::vector<TfToken> &whole,
           std::vector<TextOp> *ops)
{
    std::vector<TfToken> fields = ValueFields(edited, path);
    const std::vector<TfToken> theirs = ValueFields(live, path);
    fields.insert(fields.end(), theirs.begin(), theirs.end());
    std::sort(fields.begin(), fields.end());
    fields.erase(std::unique(fields.begin(), fields.end()), fields.end());
    std::vector<TextOp> found;
    for (const TfToken &field : fields) {
        VtValue value = edited->GetField(path, field);
        if (value == live->GetField(path, field)) {
            continue;
        }
        if (std::find(whole.begin(), whole.end(), field) != whole.end()) {
            return false;
        }
        TextOp op;
        op.kind = TextOp::Field;
        op.path = path;
        op.field = field;
        op.value = std::move(value);
        found.push_back(std::move(op));
    }
    ops->insert(ops->end(), std::make_move_iterator(found.begin()),
                std::make_move_iterator(found.end()));
    return true;
}

void
DiffProperty(const SdfLayerHandle &edited, const SdfLayerHandle &live,
             const SdfPath &path, std::vector<TextOp> *ops)
{
    // Connections and targets keep a spec per path beside their list, and
    // an attribute's values are of its type: those go with the whole spec.
    const std::vector<TfToken> whole{SdfFieldKeys->ConnectionPaths,
                                     SdfFieldKeys->TargetPaths,
                                     SdfFieldKeys->TypeName};
    if (edited->GetSpecType(path) != live->GetSpecType(path) ||
        !SameTargets(edited, live, path) ||
        !DiffFields(edited, live, path, whole, ops)) {
        Replace(path, ops);
    }
}

void
DiffPrim(const SdfLayerHandle &edited, const SdfLayerHandle &live,
         const SdfPath &path, std::vector<TextOp> *ops)
{
    const bool root = path == SdfPath::AbsoluteRootPath();
    if (!root) {
        std::vector<TfToken> sets =
            Names(edited, path, SdfChildrenKeys->VariantSetChildren);
        std::vector<TfToken> theirs =
            Names(live, path, SdfChildrenKeys->VariantSetChildren);
        bool same = sets == theirs;
        for (size_t i = 0; same && i < sets.size(); ++i) {
            same = DeepEqual(
                edited, live,
                ChildPath(path, SdfChildrenKeys->VariantSetChildren, sets[i]));
        }
        if (!same) {
            return Replace(path, ops);
        }
    }
    DiffFields(edited, live, path, {}, ops);

    auto members = [&](const TfToken &key, std::vector<TfToken> *mine,
                       std::vector<TfToken> *theirs) {
        *mine = Names(edited, path, key);
        *theirs = Names(live, path, key);
    };
    auto has = [](const std::vector<TfToken> &names, const TfToken &name) {
        return std::find(names.begin(), names.end(), name) != names.end();
    };
    std::vector<TfToken> mine;
    std::vector<TfToken> theirs;
    if (!root) {
        members(SdfChildrenKeys->PropertyChildren, &mine, &theirs);
        for (const TfToken &name : theirs) {
            if (!has(mine, name)) {
                Replace(path.AppendProperty(name), ops);
            }
        }
        for (const TfToken &name : mine) {
            const SdfPath property = path.AppendProperty(name);
            if (has(theirs, name)) {
                DiffProperty(edited, live, property, ops);
            } else {
                Replace(property, ops);
            }
        }
    }

    members(SdfChildrenKeys->PrimChildren, &mine, &theirs);
    const bool reordered = mine != theirs && !mine.empty();
    if (reordered) {
        // Pins the order as it is, so that undoing the operations below,
        // which puts a prim back at the end, ends in this order again.
        TextOp pin;
        pin.kind = TextOp::Order;
        pin.path = path;
        pin.order = theirs;
        ops->push_back(std::move(pin));
    }
    for (const TfToken &name : theirs) {
        if (!has(mine, name)) {
            Replace(path.AppendChild(name), ops);
        }
    }
    for (const TfToken &name : mine) {
        const SdfPath child = path.AppendChild(name);
        if (has(theirs, name)) {
            DiffPrim(edited, live, child, ops);
        } else {
            Replace(child, ops);
        }
    }
    if (reordered) {
        TextOp order;
        order.kind = TextOp::Order;
        order.path = path;
        order.order = mine;
        ops->push_back(std::move(order));
    }
}

} // namespace

std::vector<TextLayer>
TextLayers(const UsdStageRefPtr &stage)
{
    std::vector<TextLayer> out;
    const SdfLayerHandleVector local = stage->GetLayerStack(true);
    const SdfLayerHandleVector files = stage->GetLayerStack(false);
    const SdfLayerHandle target = stage->GetEditTarget().GetLayer();
    auto add = [&](const SdfLayerHandle &layer, bool isLocal) {
        TextLayer entry;
        entry.layer = layer;
        entry.identifier = layer->GetIdentifier();
        entry.local = isLocal;
        entry.session = isLocal && std::find(files.begin(), files.end(),
                                             layer) == files.end();
        entry.name = layer == stage->GetSessionLayer() ? std::string("session")
                                                       : LayerName(layer);
        entry.anonymous = layer->IsAnonymous();
        entry.writable = layer->PermissionToEdit() &&
                         (entry.anonymous || layer->PermissionToSave());
        entry.editTarget = layer == target;
        entry.dirty = layer->IsDirty();
        out.push_back(std::move(entry));
    };
    for (const SdfLayerHandle &layer : local) {
        add(layer, true);
    }
    const size_t first = out.size();
    for (const SdfLayerHandle &layer : stage->GetUsedLayers(true)) {
        if (std::find(local.begin(), local.end(), layer) == local.end()) {
            add(layer, false);
        }
    }
    std::sort(out.begin() + first, out.end(),
              [](const TextLayer &a, const TextLayer &b) {
                  return std::tie(a.name, a.identifier) <
                         std::tie(b.name, b.identifier);
              });
    return out;
}

std::map<SdfPath, TextPlace>
ScanSpecs(const std::string &text)
{
    return Scanner(text).Run();
}

SdfLayerRefPtr
ParseText(const std::string &text, TextError *error)
{
    const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous("ovrigText.usda");
    TfErrorMark mark;
    const bool parsed = layer && layer->ImportFromString(text);
    if (parsed && mark.IsClean()) {
        return layer;
    }
    TextError found;
    for (auto it = mark.GetBegin(); it != mark.GetEnd(); ++it) {
        const std::string commentary = it->GetCommentary();
        if (Located(commentary, &found)) {
            break;
        }
        if (found.message.empty()) {
            found.message = commentary;
        }
    }
    mark.Clear();
    if (found.message.empty()) {
        found.message = "the text could not be parsed";
    }
    std::replace(found.message.begin(), found.message.end(), '\n', ' ');
    if (error) {
        *error = found;
    }
    return SdfLayerRefPtr();
}

std::vector<TextOp>
DiffLayers(const SdfLayerHandle &edited, const SdfLayerHandle &live)
{
    std::vector<TextOp> ops;
    DiffPrim(edited, live, SdfPath::AbsoluteRootPath(), &ops);
    return ops;
}

void
SetChildOrder(const SdfLayerHandle &layer, const SdfPath &parent,
              const std::vector<TfToken> &order)
{
    const bool root = parent == SdfPath::AbsoluteRootPath();
    const SdfPrimSpecHandle owner =
        root ? SdfPrimSpecHandle() : layer->GetPrimAtPath(parent);
    if (!root && !owner) {
        return;
    }
    SdfPrimSpecHandleVector now;
    if (root) {
        for (const SdfPrimSpecHandle &prim : layer->GetRootPrims()) {
            now.push_back(prim);
        }
    } else {
        for (const SdfPrimSpecHandle &prim : owner->GetNameChildren()) {
            now.push_back(prim);
        }
    }
    SdfPrimSpecHandleVector next;
    for (const TfToken &name : order) {
        for (const SdfPrimSpecHandle &prim : now) {
            if (prim->GetNameToken() == name) {
                next.push_back(prim);
            }
        }
    }
    for (const SdfPrimSpecHandle &prim : now) {
        if (std::find(next.begin(), next.end(), prim) == next.end()) {
            next.push_back(prim);
        }
    }
    if (next == now) {
        return;
    }
    if (root) {
        layer->SetRootPrims(next);
    } else {
        owner->SetNameChildren(next);
    }
}

} // namespace ovrig
